#include "WPalaSensor.h"

// Calibration: manual (points typed in from the settings page) and automatic (T1 read from the WPalaControl/ConnectionBox),
// both ending with the Steinhart-Hart fit that saves the coefficients

// Calibration points: temperatures sent to the stove
const float WPalaSensor::CAL_TARGETS[WPalaSensor::CAL_POINTS] = {10, 14, 17, 20, 23, 26, 30};

// A calibration is refused above this RMS error (°C): the points don't fit one curve
static constexpr float CAL_MAX_RMS = 0.2f;

// T1 comes in tenths: compared in whole tenths (in float, 10.0 - 9.9 is a bit more than 0.1)
static long tenths(float temperature) { return lroundf(temperature * 10); }

//------------------------------------------
// Calibration request from the calibration panel: pause the refresh (again) for CALIBRATION_MAX_MS
void WPalaSensor::startCalibration()
{
  if (!_calibrating)
    LOG_SERIAL_PRINTLN(F("Calibration started"));
  _calibrating = true;
  _calibrationMillis = millis();
}

//------------------------------------------
// End of calibration: the next refresh pushes the real temperature again.
// Stove feedback received during the calibration was about the calibration value: the first refresh doesn't use it for the correction
void WPalaSensor::stopCalibration()
{
  if (!_calibrating)
    return;
  LOG_SERIAL_PRINTLN(F("Calibration ended"));
  _calibrating = false;
  _firstRefreshTick = true;
  // points of an unfinished manual calibration are dropped
  for (CalPoint &point : _calPoints)
    point = {0, NAN};
}

//------------------------------------------
// Emulated thermistor resistance of the current DAC value (0 without DAC)
double WPalaSensor::dacResistance()
{
  uint16_t value = _dac.getValue();
  return value ? 10400.0 * 4096 / value - 8200 : 0;
}

//------------------------------------------
// Index in CAL_TARGETS (and _calPoints) of a calibration point temperature received by /scal, -1 if it isn't one
int8_t WPalaSensor::calPointIndex(float temperature)
{
  for (uint8_t i = 0; i < CAL_POINTS; i++)
    if (fabsf(temperature - CAL_TARGETS[i]) < 0.01f)
      return i;
  return -1;
}

//------------------------------------------
// Calculates the coefficients from the measured points, then saves them (the correction restarts from 0).
// Manual: 10°, 20° and 30° are required. Returns false with the reason in error
bool WPalaSensor::fitCalibration(ShSource kind, String &error)
{
  double resistance[CAL_POINTS];
  float temperature[CAL_POINTS];
  uint8_t index[CAL_POINTS];
  uint8_t n = 0;
  for (uint8_t i = 0; i < CAL_POINTS; i++)
    if (_calPoints[i].resistance > 0 && !isnan(_calPoints[i].stove))
    {
      resistance[n] = _calPoints[i].resistance;
      temperature[n] = _calPoints[i].stove;
      index[n++] = i;
    }
    else if (CAL_TARGETS[i] == 10 || CAL_TARGETS[i] == 20 || CAL_TARGETS[i] == 30)
    {
      error = F("10°, 20° and 30° are required");
      return false;
    }

  double a, b, c;
  if (!shFit(resistance, temperature, n, a, b, c) || !shUsable(a, b, c))
  {
    error = F("the values don't give a usable curve: check them");
    return false;
  }

  // the points must lie on one curve: RMS error of the new curve on them (always 0 with 3 points, the curve passes through them).
  // Only checked here, not shown: the settings page shows the error of each point
  if (n > 3)
  {
    double sum = 0;
    for (uint8_t i = 0; i < n; i++)
    {
      double e = temperature[i] - shTemperature(a, b, c, resistance[i]);
      sum += e * e;
    }
    if (sqrt(sum / n) > CAL_MAX_RMS)
    {
      error = F("the values don't fit one curve: check them");
      return false;
    }
  }

  // result, kept until restart
  _calResult.kind = kind;
  _calResult.count = n;
  for (uint8_t i = 0; i < n; i++)
  {
    _calResult.target[i] = CAL_TARGETS[index[i]];
    _calResult.stove[i] = temperature[i];
    _calResult.errorBefore[i] = temperature[i] - shTemperature(_shA, _shB, _shC, resistance[i]);
    _calResult.errorNow[i] = temperature[i] - shTemperature(a, b, c, resistance[i]);
  }

  // new coefficients saved: the correction was for the previous ones
  _shA = a;
  _shB = b;
  _shC = c;
  _shOrigin.source = kind;
  _shOrigin.pointCount = n;
  _shOrigin.time = nowEpoch();
  saveConfig();
  _stoveDelta = 0;
  LOG_SERIAL_PRINTLN(F("Calibration saved"));
  return true;
}

//------------------------------------------
// Starts the automatic calibration with the WPalaControl/ConnectionBox at ip: it must answer and the stove must be off.
// Returns with the reason in error when it can't start
void WPalaSensor::startAutoCalibration(uint32_t ip, String &error)
{
  if (_autoCal.state == AutoCalState::Running)
  {
    error = F("An automatic calibration is already in progress");
    return;
  }
  if (!ip)
  {
    error = F("No WPalaControl/ConnectionBox IP");
    return;
  }
  if (!_dacConnected)
    _dacConnected = _dac.begin();
  if (!_dacConnected)
  {
    error = F("DAC not connected");
    return;
  }
  float value;
  if (!cboxGet(ip, F("GET%20TMPS"), F("T1"), value) || !cboxGet(ip, F("GET%20STAT"), F("STATUS"), value))
  {
    error = F("No answer from the WPalaControl/ConnectionBox at ");
    error += IPAddress(ip).toString();
    return;
  }
  // stove status 0: off, 1: off (chrono)
  if (value != 0 && value != 1)
  {
    error = F("The stove must be off");
    return;
  }

  LOG_SERIAL_PRINTLN(F("Automatic calibration started"));
  for (CalPoint &point : _calPoints)
    point = {0, NAN};
  _autoCal.state = AutoCalState::Running;
  _autoCal.failure = AutoCalFailure::None;
  _autoCal.ip = ip;
  _autoCal.point = 0;
  _autoCal.readFailures = 0;
  startAutoCalPoint();
}

//------------------------------------------
// Sends the current point to the stove (the refresh stays paused) and checks the stove is still off
void WPalaSensor::startAutoCalPoint()
{
  setDac(CAL_TARGETS[_autoCal.point]);
  startCalibration();
  _calPoints[_autoCal.point] = {dacResistance(), NAN};
  _autoCal.pointMillis = millis();
  _autoCal.lastReadMillis = millis() - AUTOCAL_READ_PERIOD_MS; // first T1 read right away
  _autoCal.firstT1 = NAN;
  _autoCal.stableT1 = NAN;
  _autoCal.t1 = NAN;

  float status;
  if (!cboxGet(_autoCal.ip, F("GET%20STAT"), F("STATUS"), status))
  {
    if (++_autoCal.readFailures >= 3)
      endAutoCalibration(AutoCalFailure::NoAnswer);
  }
  else if (status != 0 && status != 1)
    endAutoCalibration(AutoCalFailure::StoveOn);
  if (_autoCal.state == AutoCalState::Running) // endAutoCalibration already sends the status
    broadcastMqttStatus();
}

//------------------------------------------
// Automatic calibration, called by appRun: reads T1 every AUTOCAL_READ_PERIOD_MS; a point is measured once sent for
// AUTOCAL_MIN_POINT_MS and T1 within 0.1° for AUTOCAL_STABLE_MS. After the last point, the coefficients are calculated and saved
void WPalaSensor::runAutoCalibration()
{
  if (_autoCal.state != AutoCalState::Running || millis() - _autoCal.lastReadMillis < AUTOCAL_READ_PERIOD_MS)
    return;
  _autoCal.lastReadMillis = millis();

  float t1;
  if (!cboxGet(_autoCal.ip, F("GET%20TMPS"), F("T1"), t1))
  {
    if (++_autoCal.readFailures >= 3)
      endAutoCalibration(AutoCalFailure::NoAnswer);
    return;
  }
  _autoCal.readFailures = 0;
  _autoCal.t1 = t1;

  const float target = CAL_TARGETS[_autoCal.point];
  const uint32_t elapsed = millis() - _autoCal.pointMillis;
  if (isnan(_autoCal.firstT1))
    _autoCal.firstT1 = t1;
  // T1 holds while within one step (0.1°) of where it started to hold: a flicker between two tenths is stable
  if (isnan(_autoCal.stableT1) || labs(tenths(t1) - tenths(_autoCal.stableT1)) > 1)
  {
    _autoCal.stableT1 = t1;
    _autoCal.stableSinceMillis = millis();
    _autoCal.stableSum = 0;
    _autoCal.stableCount = 0;
  }
  _autoCal.stableSum += t1;
  _autoCal.stableCount++;

  if (elapsed >= AUTOCAL_MIN_POINT_MS)
  {
    // T1 should have moved toward a point far from where it started: WPalaSensor not connected to the stove probe input?
    if (labs(tenths(target) - tenths(_autoCal.firstT1)) > 10 && labs(tenths(t1) - tenths(_autoCal.firstT1)) < 2)
      return endAutoCalibration(AutoCalFailure::NotMoving);

    if (millis() - _autoCal.stableSinceMillis >= AUTOCAL_STABLE_MS)
    {
      // measured: the average of T1 while it held (between two tenths when it flickers), to the hundredth
      const float measured = roundf(_autoCal.stableSum / _autoCal.stableCount * 100) / 100;
      if (fabsf(measured - target) > 5)
        return endAutoCalibration(AutoCalFailure::TooFar);

      _calPoints[_autoCal.point].stove = measured;
      if (++_autoCal.point < CAL_POINTS)
        return startAutoCalPoint();

      // all points measured
      String error;
      if (!fitCalibration(ShSource::Automatic, error))
        return endAutoCalibration(AutoCalFailure::BadFit);
      return endAutoCalibration();
    }
  }
  if (elapsed >= AUTOCAL_MAX_POINT_MS)
    return endAutoCalibration(AutoCalFailure::NotStable);

  broadcastMqttStatus();
}

//------------------------------------------
// Ends the automatic calibration in progress, back to the real temperature: done (coefficients saved by fitCalibration)
// without failure, otherwise failed with that reason (coefficients unchanged)
void WPalaSensor::endAutoCalibration(AutoCalFailure failure /* = AutoCalFailure::None */)
{
  if (_autoCal.state != AutoCalState::Running)
    return;
  LOG_SERIAL_PRINTLN(failure == AutoCalFailure::None ? F("Automatic calibration done") : F("Automatic calibration aborted"));
  _autoCal.state = failure == AutoCalFailure::None ? AutoCalState::Done : AutoCalState::Failed;
  _autoCal.failure = failure;
  _autoCal.endMillis = millis();
  stopCalibration();
  _needRefresh = true;
  broadcastMqttStatus();
}

//------------------------------------------
// Estimated seconds left of the automatic calibration in progress (AUTOCAL_POINT_ESTIMATE_MS per point)
uint16_t WPalaSensor::autoCalSecondsLeft()
{
  uint32_t elapsed = millis() - _autoCal.pointMillis;
  uint32_t current = elapsed < AUTOCAL_POINT_ESTIMATE_MS ? AUTOCAL_POINT_ESTIMATE_MS - elapsed : 0;
  return (current + (CAL_POINTS - 1 - _autoCal.point) * AUTOCAL_POINT_ESTIMATE_MS) / 1000;
}

//------------------------------------------
// Calibration state for the settings page (/gcal): coefficients and their source, manual points, last result
void WPalaSensor::fillCalibrationJSON(JsonVariant json)
{
  json[F("sha")] = serialized(String(_shA, 16));
  json[F("shb")] = serialized(String(_shB, 16));
  json[F("shc")] = serialized(String(_shC, 16));
  json[F("shsrc")] = static_cast<uint8_t>(_shOrigin.source);
  json[F("shpts")] = _shOrigin.pointCount;
  json[F("shtime")] = _shOrigin.time;
  json[F("calibrating")] = _calibrating;
  // WPalaControl/ConnectionBox of the Stove feedback, used by the automatic calibration (empty: an IP must be given)
  json[F("cboxip")] = _ha.cboxProtocol == CBoxProtocol::Http ? WifiMan::ipToCString(_ha.http.cboxIp) : "";

  // automatic calibration: state (0 none, 1 running, 2 done, 3 failed)
  JsonObject autoCal = json[F("auto")].to<JsonObject>();
  autoCal[F("state")] = static_cast<uint8_t>(_autoCal.state);
  if (_autoCal.state != AutoCalState::Idle)
  {
    autoCal[F("ip")] = WifiMan::ipToCString(_autoCal.ip);
    autoCal[F("failure")] = static_cast<uint8_t>(_autoCal.failure);
    autoCal[F("point")] = _autoCal.point; // index of the point in progress (or of the failed one)
  }
  if (_autoCal.state == AutoCalState::Running)
  {
    autoCal[F("left")] = autoCalSecondsLeft();
    autoCal[F("elapsed")] = (millis() - _autoCal.pointMillis) / 1000; // in the current point
    if (!isnan(_autoCal.t1))
      autoCal[F("t1")] = _autoCal.t1;
  }

  // manual points: [target, measured by the stove or null], only the ones sent
  JsonArray points = json[F("points")].to<JsonArray>();
  for (uint8_t i = 0; i < CAL_POINTS; i++)
    if (_calPoints[i].resistance > 0)
    {
      JsonArray point = points.add<JsonArray>();
      point.add(CAL_TARGETS[i]);
      if (isnan(_calPoints[i].stove))
        point.add(nullptr);
      else
        point.add(_calPoints[i].stove);
    }

  // last result: [target, stove, error before, error now]
  if (_calResult.count)
  {
    JsonObject result = json[F("result")].to<JsonObject>();
    result[F("kind")] = static_cast<uint8_t>(_calResult.kind);
    JsonArray rows = result[F("rows")].to<JsonArray>();
    for (uint8_t i = 0; i < _calResult.count; i++)
    {
      JsonArray row = rows.add<JsonArray>();
      row.add(_calResult.target[i]);
      row.add(_calResult.stove[i]);
      row.add(round(_calResult.errorBefore[i] * 100) / 100);
      row.add(round(_calResult.errorNow[i] * 100) / 100);
    }
  }
}

//------------------------------------------
// /scal: calibration requests of the settings page (set, measured, fit, auto, end)
void WPalaSensor::handleScal(WebServer &server)
{
  JsonDocument json;
  DeserializationError error = deserializeJson(json, server.arg(F("plain")));

  if (error)
  {
    server.send(400, F("text/html"), F("Malformed JSON"));
    return;
  }

  JsonVariant jv;

  // end of calibration (panel closed, page left...): back to the real temperature right away
  if (json[F("end")].is<JsonVariant>() && _calibrating)
  {
    endAutoCalibration(AutoCalFailure::Ended);
    stopCalibration();
    _needRefresh = true;
  }

  // automatic calibration: with the WPalaControl/ConnectionBox of the Stove feedback, otherwise with the ip given
  if (json[F("auto")].is<JsonVariant>())
  {
    uint32_t ip = 0;
    IPAddress address;
    if (_ha.cboxProtocol == CBoxProtocol::Http)
      ip = _ha.http.cboxIp;
    else if (address.fromString(json[F("ip")] | ""))
      ip = (uint32_t)address;
    String error;
    startAutoCalibration(ip, error);
    server.send(error.length() ? 409 : 200, F("text/html"), error);
    return;
  }

  // the automatic calibration sets the DAC by itself: only end is accepted meanwhile
  if (_autoCal.state == AutoCalState::Running && !json[F("end")].is<JsonVariant>())
  {
    server.send(409, F("text/html"), F("Automatic calibration in progress"));
    return;
  }

  // calibration point to send to the stove (one of CAL_TARGETS): the Set button
  if ((jv = json[F("set")]).is<JsonVariant>())
  {
    int8_t i = calPointIndex(jv.as<float>());
    if (i < 0)
    {
      server.send(400, F("text/html"), F("Not a calibration point"));
      return;
    }
    setDac(CAL_TARGETS[i]);
    // pause the refresh (time to look at the value on the stove)
    startCalibration();
    // the resistance sent is kept, the stove value is asked again
    _calPoints[i] = {dacResistance(), NAN};
  }

  // temperature displayed by the stove for a point set before (manual calibration): the OK button
  if ((jv = json[F("measured")]).is<JsonVariant>())
  {
    int8_t i = calPointIndex(jv.as<float>());
    float stove = json[F("stove")] | NAN;
    if (i < 0 || !_calibrating || !(_calPoints[i].resistance > 0))
    {
      server.send(400, F("text/html"), F("Set this temperature first"));
      return;
    }
    if (isnan(stove) || fabsf(stove - CAL_TARGETS[i]) > 5)
    {
      server.send(400, F("text/html"), F("The stove value must be within 5° of the temperature sent"));
      return;
    }
    _calPoints[i].stove = roundTenth(stove);
    startCalibration();
  }

  // calculate and save the coefficients from the points (manual calibration), then back to the real temperature
  if (json[F("fit")].is<JsonVariant>())
  {
    String error;
    if (!fitCalibration(ShSource::Manual, error))
    {
      server.send(400, F("text/html"), error);
      return;
    }
    stopCalibration();
    _autoCal.state = AutoCalState::Idle; // an earlier automatic calibration's result no longer applies
    _needRefresh = true;
  }

#if DEVELOPPER_MODE

  // look for dac requested position
  if ((jv = json[F("dac")]).is<JsonVariant>())
  {
    // convert and set it
    setDacValue(jv.as<int>());
    // pause the refresh (time to look at the value on the stove)
    startCalibration();
  }

  // look for resistance to apply
  if ((jv = json[F("resistance")]).is<JsonVariant>())
  {
    // convert resistance value and call right function
    setDac(jv.as<int>());
    // pause the refresh (time to look at the value on the stove)
    startCalibration();
  }
#endif

  server.send(200);

  // show the calibration state (and the DAC value) on the status page
  broadcastMqttStatus();
}
