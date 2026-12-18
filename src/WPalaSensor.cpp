#include "WPalaSensor.h"

static float roundTenth(float v) { return round(v * 10.0f) / 10.0f; }

// Temperature range the simulator can send to the stove: below 0°C the stove reads 0°C,
// above 65°C (DAC code 4000) the MCP4725 output is no longer accurate (near its supply rail)
static constexpr float ROOM_TEMPERATURE_MIN = 0.0f;
static constexpr float ROOM_TEMPERATURE_MAX = 65.0f;

// Emulated thermistor resistance limit (ohms): the DAC already gives its minimum (1) above about 21 MΩ, and 8200 + resistance stays far from int overflow
static constexpr int MAX_RESISTANCE = 100000000;

// Calibration points: temperatures sent to the stove
const float WPalaSensor::CAL_TARGETS[WPalaSensor::CAL_POINTS] = {10, 14, 17, 20, 23, 26, 30};

// A calibration is refused above this RMS error (°C): the points don't fit one curve
static constexpr float CAL_MAX_RMS = 0.2f;

// Steinhart-Hart: 1/T = A + B ln(R) + C ln(R)^3, T in kelvin
static double shTemperature(double a, double b, double c, double resistance)
{
  double l = log(resistance);
  return 1 / (a + b * l + c * l * l * l) - 273.15;
}

// Steinhart-Hart reverse function: resistance of the thermistor at temperature (°C), NaN or infinite with bad coefficients
static double shResistance(double a, double b, double c, float temperature)
{
  double x = (1 / c) * (a - (1 / (temperature + 273.15)));
  double y = sqrt(pow(b / (3 * c), 3) + pow(x / 2, 2));
  return exp(cbrt(y - (x / 2)) - cbrt(y + (x / 2)));
}

// Least squares fit of the Steinhart-Hart coefficients to n points (resistance, °C), n >= 3 (exact with 3 points).
// Modified Gram-Schmidt on the columns 1, ln(R), ln(R)^3: they are nearly collinear, normal equations would lose precision
static bool shFit(const double *resistance, const float *temperature, uint8_t n, double &a, double &b, double &c)
{
  if (n < 3 || n > 7)
    return false;
  double q[4][7]; // columns 1, L, L^3, then 1/T
  for (uint8_t i = 0; i < n; i++)
  {
    double l = log(resistance[i]);
    q[0][i] = 1;
    q[1][i] = l;
    q[2][i] = l * l * l;
    q[3][i] = 1 / (temperature[i] + 273.15);
  }
  double r[3][4] = {};
  for (uint8_t j = 0; j < 4; j++)
  {
    double before = 0; // column norm before removing the previous columns
    for (uint8_t i = 0; i < n; i++)
      before += q[j][i] * q[j][i];
    for (uint8_t k = 0; k < j && k < 3; k++)
    {
      double dot = 0;
      for (uint8_t i = 0; i < n; i++)
        dot += q[k][i] * q[j][i];
      r[k][j] = dot;
      for (uint8_t i = 0; i < n; i++)
        q[j][i] -= dot * q[k][i];
    }
    if (j == 3)
      break;
    double norm = 0;
    for (uint8_t i = 0; i < n; i++)
      norm += q[j][i] * q[j][i];
    // nothing left of the column (e.g. two points with the same resistance): no single solution
    if (!(norm > 1e-18 * before))
      return false;
    norm = sqrt(norm);
    r[j][j] = norm;
    for (uint8_t i = 0; i < n; i++)
      q[j][i] /= norm;
  }
  c = r[2][3] / r[2][2];
  b = (r[1][3] - r[1][2] * c) / r[1][1];
  a = (r[0][3] - r[0][1] * b - r[0][2] * c) / r[0][0];
  return isfinite(a) && isfinite(b) && isfinite(c);
}

// Usable coefficients: from 0 to 65°C the resistance exists and decreases (no infinite, negative or folding curve)
static bool shUsable(double a, double b, double c)
{
  double previous = INFINITY;
  for (int t = 0; t <= 65; t += 5)
  {
    double resistance = shResistance(a, b, c, t);
    if (!isfinite(resistance) || resistance <= 0 || resistance >= previous)
      return false;
    previous = resistance;
  }
  return true;
}

// Current time (epoch), 0 until the time is known
static uint32_t nowEpoch()
{
  time_t now = time(nullptr);
  return now > 1000000000 ? (uint32_t)now : 0;
}

static bool parseMqttTemperature(const uint8_t *payload, unsigned int length, bool isJSONPayload,
                                 const char *temperatureKey, float &temperature)
{
  if (!payload || !temperatureKey)
    return false;

  const char *p = (const char *)payload;
  const char *end = p + length;

  // For JSON: start just after "key":
  if (isJSONPayload)
  {
    size_t keyLength = strlen(temperatureKey);
    while (p + keyLength + 3 <= end && !(p[0] == '"' && !memcmp(p + 1, temperatureKey, keyLength) && p[keyLength + 1] == '"' && p[keyLength + 2] == ':'))
      p++;
    if (keyLength == 0 || p + keyLength + 3 > end)
      return false;
    p += keyLength + 3;
  }

  // the number, after optional blanks ("21.5 °C" gives "21.5"); too long to be a temperature: rejected
  while (p < end && isspace((unsigned char)*p))
    p++;
  char buffer[8];
  size_t len = 0;
  while (p + len < end && p[len] && strchr("0123456789+-.eE", p[len]))
    if (++len >= sizeof(buffer))
      return false;
  memcpy(buffer, p, len);
  buffer[len] = 0;

  char *endPtr;
  temperature = strtof(buffer, &endPtr);
  return len > 0 && endPtr == buffer + len;
}

//-----------------------------------------------------------------------
// Steinhart–Hart reverse function
//-----------------------------------------------------------------------
void WPalaSensor::setDac(float temperature, bool EEPROM /* = false*/)
{
  // NaN: nothing to send, the DAC keeps its value (its conversion to int below would be undefined)
  if (isnan(temperature))
    return;

  // limited to the range the simulator can send
  temperature = constrain(temperature, ROOM_TEMPERATURE_MIN, ROOM_TEMPERATURE_MAX);

  // calculate resistance value based on provided temperature
  double resistance = shResistance(_shA, _shB, _shC, temperature);

  // bad Steinhart-Hart coefficients (e.g. C = 0) give no usable resistance: the DAC keeps its value
  if (!isfinite(resistance) || resistance < 0 || resistance > MAX_RESISTANCE)
    return;

  setDac((int)resistance, EEPROM);
}
//-----------------------------------------------------------------------
// Set DAC equivalent resistance
//-----------------------------------------------------------------------
void WPalaSensor::setDac(int resistance, bool EEPROM /* = false*/)
{
  // a negative resistance (e.g. from bad coefficients) would divide by zero or give a negative value
  if (resistance < 0)
    resistance = 0;
  // and a huge one would overflow 8200 + resistance (the DAC minimum is reached long before)
  if (resistance > MAX_RESISTANCE)
    resistance = MAX_RESISTANCE;

  // calculate DAC value
  uint32_t value = 8200 + 2200;
  value *= 4096;
  value /= 8200 + resistance;

  setDacValue(value, EEPROM);
}

//-----------------------------------------------------------------------
// Set DAC raw value, kept between 1 and 4095:
// 4095 is the DAC maximum and 0 would make the resistance calculation of /gdac divide by zero
//-----------------------------------------------------------------------
void WPalaSensor::setDacValue(int value, bool EEPROM /* = false*/)
{
  // without DAC, MCP4725 library calls would wait forever for the EEPROM ready bit
  // so retry to initialize it if it was missing
  if (!_dacConnected)
    _dacConnected = _dac.begin();
  if (!_dacConnected)
    return;

  value = constrain(value, 1, MCP4725_MAXVALUE);

  // if EEPROM is true
  if (EEPROM)
  {
    if (_dac.readEEPROM() != value)
      _dac.writeDAC(value, true);
  }
  else
  {
    if (_dac.getValue() != value)
      _dac.setValue(value);
  }
}

//------------------------------------------
// Fetch HA temperature via HTTP and update _haTemperature / _haTemperatureMillis
void WPalaSensor::fetchHaTemperatureHttp()
{
  WiFiClient client;
  WiFiClientSecure clientSecure;

  HTTPClient http;
  char httpBuffer[320];

  // set timeOut
  http.setTimeout(5000);

  // try to get HomeAutomation sensor value -----------------

  // build the complete URI
  switch (_ha.http.type)
  {
  case HaHttpType::Jeedom:
    snprintf_P(httpBuffer, sizeof(httpBuffer), PSTR("http%s://%s/core/api/jeeApi.php?apikey=%s&type=cmd&id=%d"),
               _ha.http.tls ? "s" : "", _ha.http.hostname, _ha.http.secret, _ha.http.temperatureId);
    break;
  case HaHttpType::Fibaro:
    snprintf_P(httpBuffer, sizeof(httpBuffer), PSTR("http%s://%s/api/devices?id=%d"),
               _ha.http.tls ? "s" : "", _ha.http.hostname, _ha.http.temperatureId);
    break;
  case HaHttpType::HomeAssistant:
    snprintf_P(httpBuffer, sizeof(httpBuffer), PSTR("http%s://%s/api/states/%s"),
               _ha.http.tls ? "s" : "", _ha.http.hostname, _ha.http.homeassistant.entityId);
    break;
  }

  // if not TLS then use client, else use clientSecure
  if (!_ha.http.tls)
    http.begin(client, httpBuffer);
  else
  {
    clientSecure.setInsecure();
    http.begin(clientSecure, httpBuffer);
  }

  // For Fibaro, Pass authentication if specified in configuration
  if (_ha.http.type == HaHttpType::Fibaro && _ha.http.fibaro.username[0])
    http.setAuthorization(_ha.http.fibaro.username, _ha.http.secret);

  // For HomeAssistant, Pass long-lived access token and set content type
  if (_ha.http.type == HaHttpType::HomeAssistant)
  {
    snprintf_P(httpBuffer, sizeof(httpBuffer), PSTR("Bearer %s"), _ha.http.secret);
    http.addHeader(F("Authorization"), httpBuffer);
    http.addHeader(F("Content-Type"), F("application/json"));
  }

  // send request
  _haRequestResult = http.GET();

  if (_haRequestResult == 200)
  {
    WiFiClient *stream = http.getStreamPtr();

    char payload[60] = {0};
    int nb = 0;

    switch (_ha.http.type)
    {
    case HaHttpType::Jeedom:

      nb = stream->readBytes(payload, 5);
      payload[nb] = 0;
      break;

    case HaHttpType::Fibaro:

      while (http.connected() && stream->find("\"value\""))
      {
        // go to first next double quote (or return false if a comma appears first)
        if (stream->findUntil("\"", ","))
        {
          // read value (read until next doublequote)
          nb = stream->readBytesUntil('"', payload, sizeof(payload) - 1);
          payload[nb] = 0;
        }
      }
      break;

    case HaHttpType::HomeAssistant:

      while (http.connected() && stream->find("\"state\""))
      {
        // go to first next double quote (or return false if a comma appears first)
        if (stream->findUntil("\"", ","))
        {
          // read value (read until next doublequote)
          nb = stream->readBytesUntil('"', payload, sizeof(payload) - 1);
          payload[nb] = 0;
        }
      }
      break;
    }

    // if we readed some bytes
    if (nb)
    {
      // convert to float
      char *endPtr;
      float haTemperature = strtof(payload, &endPtr);

      // if we got a correct value (at least one character was parsed)
      if (endPtr != payload)
      {
        // round to tenth and store in global _haTemperature
        _haTemperature = roundTenth(haTemperature);
        _haTemperatureMillis = millis();
      }
    }
  }
  http.end();
}

//------------------------------------------
// Sends a command to a WPalaControl/ConnectionBox (e.g. GET%20TMPS) and reads the number given for key (e.g. T1).
// httpCode (optional) gets the HTTP answer code
bool WPalaSensor::cboxGet(uint32_t ip, const __FlashStringHelper *command, const __FlashStringHelper *key, float &value, int *httpCode /* = nullptr */)
{
  WiFiClient client;
  HTTPClient http;

  // set timeOut
  http.setTimeout(5000);

  String url(F("http://"));
  url += IPAddress(ip).toString();
  url += F("/cgi-bin/sendmsg.lua?cmd=");
  url += command;
  http.begin(client, url);

  bool found = false;
  int code = http.GET();
  if (httpCode)
    *httpCode = code;

  // if we get successfull HTTP answer and find the key in it
  String quotedKey('"');
  quotedKey += key;
  quotedKey += '"';
  if (code == 200 && http.getStreamPtr()->find(quotedKey.c_str()))
  {
    char payload[8];
    // read until the comma into payload variable
    int nb = http.getStreamPtr()->readBytesUntil(',', payload, sizeof(payload) - 1);
    payload[nb] = 0; // end payload char[]

    // look for start position of the value
    uint8_t pos = 0;
    while (pos < nb && (payload[pos] == ' ' || payload[pos] == ':' || payload[pos] == '\t'))
      pos++;

    // convert to float: correct if at least one character was parsed
    char *endPtr;
    float parsed = strtof(payload + pos, &endPtr);
    if (endPtr != payload + pos)
    {
      value = parsed;
      found = true;
    }
  }
  http.end();
  return found;
}

//------------------------------------------
// Fetch CBox stove temperature via HTTP and update _stoveTemperature / _stoveTemperatureMillis
void WPalaSensor::fetchCBoxTemperatureHttp()
{
  float stoveTemperature;
  if (cboxGet(_ha.http.cboxIp, F("GET%20TMPS"), F("T1"), stoveTemperature, &_stoveRequestResult))
  {
    _stoveTemperature = stoveTemperature;
    _stoveTemperatureMillis = millis();
  }
}

//-----------------------------------------------------------------------
// Main Refresh method
//-----------------------------------------------------------------------
void WPalaSensor::refresh()
{
  // LOG
  LOG_SERIAL_PRINTLN(F("refresh"));

  // if MQTT protocol is enabled and connected then publish Core, Wifi and WPalaControl status
  if (_ha.protocol == HaProtocol::Mqtt && _mqttMan.connected())
  {
    mqttPublishAllStatus(_mqttMan);
  }

  // calibration in progress: the DAC keeps the calibration value (status still sent, with the time left)
  if (_calibrating)
  {
    broadcastMqttStatus();
    return;
  }

  float temperatureToDisplay;

  // read temperature from the local sensor
  _owTemperature = _ds18b20.readTemp();
  if (isnan(_owTemperature))
    _owTemperature = 20.0; // if reading of local sensor failed so push 20°C
  else
    _owTemperature = roundTenth(_owTemperature); // round to tenth

  // fetch remote temperatures
  if (_ha.protocol == HaProtocol::Http && WiFi.isConnected())
    fetchHaTemperatureHttp();

  if (_ha.cboxProtocol == CBoxProtocol::Http && WiFi.isConnected())
    fetchCBoxTemperatureHttp();

  // if Home Automation protocol is defined and temperature is not too old

  if (_ha.protocol != HaProtocol::Disabled && (millis() - _haTemperatureMillis) < (uint32_t)_ha.temperatureTimeout * 1000)
  {
    temperatureToDisplay = _haTemperature;
    _haTemperatureUsed = true;
  }
  else
  {
    temperatureToDisplay = _owTemperature;
    _haTemperatureUsed = false;
  }

  // if Connection Box protocol is defined and stove temperature arrived after last refresh and not first refresh tick
  if (_ha.cboxProtocol != CBoxProtocol::Disabled && (millis() - _stoveTemperatureMillis) < (uint32_t)_refreshPeriod * 1000 && !_firstRefreshTick)
  {
    _stoveDelta += (_lastTemperatureUsed - _stoveTemperature) / 2.5F;
    // limit the stove delta to ±5.0°C
    _stoveDelta = constrain(_stoveDelta, -5.0F, 5.0F);
  }
  // else if stove temperature is too old (older for more than timeout) then reset delta
  else if ((millis() - _stoveTemperatureMillis) >= (uint32_t)_ha.cboxTemperatureTimeout * 1000)
  {
    _stoveDelta = 0;
  }

  // Set DAC position according to resistance calculated from temperature to display with delta
  // (limited to the room temperature range, like setDac does)
  _pushedTemperature = constrain(temperatureToDisplay + _stoveDelta, ROOM_TEMPERATURE_MIN, ROOM_TEMPERATURE_MAX);
  setDac(_pushedTemperature);

  _lastTemperatureUsed = temperatureToDisplay;

  _pushedTemperatureMillis = millis();

  // broadcast refreshed values via SSE
  JsonDocument json;
  fillStatusJSON(json);
  _sse.broadcast(json);

  // if first refresh tick then set flag to false
  if (_firstRefreshTick)
    _firstRefreshTick = false;

#if DEVELOPPER_MODE

  // publish to MQTT
  if (_mqttMan.connected())
  {
    char topic[MQTTMan::baseTopicSize + 14]; // 14 = len("/TempToDisplay")
    char val[9];

    // publish oneWire temperature
    snprintf_P(topic, sizeof(topic), PSTR("%s/OWTemp"), _mqttMan.getBaseTopic());
    dtostrf(_owTemperature, 1, 2, val);
    _mqttMan.publish(topic, val, true);

    // publish Home Automation temperature
    snprintf_P(topic, sizeof(topic), PSTR("%s/HATemp"), _mqttMan.getBaseTopic());
    dtostrf(_haTemperature, 1, 2, val);
    _mqttMan.publish(topic, val, true);

    // publish temperature to display
    snprintf_P(topic, sizeof(topic), PSTR("%s/TempToDisplay"), _mqttMan.getBaseTopic());
    dtostrf(temperatureToDisplay, 1, 2, val);
    _mqttMan.publish(topic, val, true);

    // publish last used temperature
    snprintf_P(topic, sizeof(topic), PSTR("%s/LastTempUsed"), _mqttMan.getBaseTopic());
    dtostrf(_lastTemperatureUsed, 1, 2, val);
    _mqttMan.publish(topic, val, true);

    // publish Stove temperature
    snprintf_P(topic, sizeof(topic), PSTR("%s/StoveTemp"), _mqttMan.getBaseTopic());
    dtostrf(_stoveTemperature, 1, 2, val);
    _mqttMan.publish(topic, val, true);

    // publish Delta
    snprintf_P(topic, sizeof(topic), PSTR("%s/Delta"), _mqttMan.getBaseTopic());
    dtostrf(_stoveDelta, 1, 2, val);
    _mqttMan.publish(topic, val, true);

    // publish Pushed temperature
    snprintf_P(topic, sizeof(topic), PSTR("%s/PushedTemp"), _mqttMan.getBaseTopic());
    dtostrf(_pushedTemperature, 1, 2, val);
    _mqttMan.publish(topic, val, true);
  }
#endif
}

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
// Index in CAL_TARGETS (and _calPoints) of a calibration point temperature received by /sdac, -1 if it isn't one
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
  if (isnan(_autoCal.stableT1) || fabsf(t1 - _autoCal.stableT1) > 0.1f)
  {
    _autoCal.stableT1 = t1;
    _autoCal.stableSinceMillis = millis();
  }

  if (elapsed >= AUTOCAL_MIN_POINT_MS)
  {
    // T1 should have moved toward a point far from where it started: WPalaSensor not connected to the stove probe input?
    if (fabsf(target - _autoCal.firstT1) > 1 && fabsf(t1 - _autoCal.firstT1) < 0.2f)
      return endAutoCalibration(AutoCalFailure::NotMoving);

    if (millis() - _autoCal.stableSinceMillis >= AUTOCAL_STABLE_MS)
    {
      if (fabsf(t1 - target) > 5)
        return endAutoCalibration(AutoCalFailure::TooFar);

      _calPoints[_autoCal.point].stove = t1;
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
// Broadcast current MQTT connection state via SSE (used as connected and disconnected callback)
void WPalaSensor::broadcastMqttStatus()
{
  JsonDocument json;
  fillStatusJSON(json);
  _sse.broadcast(json);
}

//------------------------------------------
// Connect then Subscribe to MQTT
void WPalaSensor::mqttConnectedCallback()
{

  // Subscribe to needed topic
  // if Home Automation is configured for MQTT
  if (_ha.protocol == HaProtocol::Mqtt)
    _mqttMan.subscribe(_ha.mqtt.temperatureTopic);

  // if Connection Box/PalaControl is configured for MQTT
  if (_ha.cboxProtocol == CBoxProtocol::Mqtt)
    _mqttMan.subscribe(_ha.mqtt.cboxT1Topic);

  // subscribe to update/install topic
  _mqttUpdate.subscribe(_mqttMan);

  // subscribe to Home Assistant status topic and request discovery publish
  _mqttHassDiscovery.subscribe(_mqttMan, _ha.mqtt.hassDiscoveryEnabled, _ha.mqtt.hassDiscoveryPrefix);

  broadcastMqttStatus();
}

//------------------------------------------
// Callback used when an MQTT message arrived
void WPalaSensor::mqttMessageCallback(char *topic, uint8_t *payload, unsigned int length)
{
  // if Home Automation is configured for MQTT and topic match
  if (_ha.protocol == HaProtocol::Mqtt && !strcmp(topic, _ha.mqtt.temperatureTopic))
  {
    float haTemperature;
    if (parseMqttTemperature(payload, length, _ha.mqtt.isJSONPayload,
                             _ha.mqtt.temperatureKey, haTemperature))
    {
      _haTemperature = roundTenth(haTemperature);
      _haTemperatureMillis = millis();

      // broadcast updated HA temperature via SSE
      JsonDocument json;
      fillStatusJSON(json);
      _sse.broadcast(json);
    }
  }

  // if Home Automation is configured for MQTT and topic match
  if (_ha.cboxProtocol == CBoxProtocol::Mqtt && !strcmp(topic, _ha.mqtt.cboxT1Topic))
  {
    const bool isJSONPayload = length > 0 && payload[0] == '{';
    float stoveTemperature;
    if (parseMqttTemperature(payload, length, isJSONPayload, "T1", stoveTemperature))
    {
      _stoveTemperature = stoveTemperature;
      _stoveTemperatureMillis = millis();

      // broadcast updated CBox temperature via SSE
      JsonDocument json;
      fillStatusJSON(json);
      _sse.broadcast(json);
    }
  }

  // Home Assistant restarted: republish discovery then states (not retained)
  if (_mqttHassDiscovery.handleMessage(topic, payload, length))
    return;

  // online firmware update requested on update/install
  _mqttUpdate.handleMessage(_mqttMan, topic, payload, length);
}

//------------------------------------------
// Publish Home Assistant Discovery data to MQTT
bool WPalaSensor::mqttPublishHassDiscovery()
{
  // main device only (Core, WiFi and WPalaSensor entities)
  String uniqueIdPrefix;
  return mqttPublishHassMainDevice(_mqttMan, _ha.mqtt.hassDiscoveryPrefix, uniqueIdPrefix);
}

//------------------------------------------
// Add WPalaSensor Home Assistant entities to the main device
void WPalaSensor::mqttAddHassEntities(HassDevice &hassDevice)
{
  JsonDocument json;

  //
  // Temperature Fallback binary sensor entity
  //
  if (_ha.protocol != HaProtocol::Disabled)
  {
    deserializeJson(json, F("{"
                            "\"default_entity_id\":\"binary_sensor." CUSTOM_APP_MODEL "_temp_fallback\","
                            "\"device_class\":\"problem\","
                            "\"entity_category\":\"diagnostic\","
                            "\"icon\":\"mdi:thermometer-alert\","
                            "\"name\":\"Temperature Fallback\","
                            "\"object_id\":\"" CUSTOM_APP_MODEL "_temp_fallback\","
                            "\"state_topic\":\"~/App\","
                            "\"value_template\":\"{{ value_json.onewiretempused }}\","
                            "\"payload_on\":\"Yes\","
                            "\"payload_off\":\"No\""
                            "}"));
    hassDevice.addEntity(json, F("binary_sensor"), F("TempFallback"));
  }
}

//------------------------------------------
// Used to initialize configuration properties to default values
void WPalaSensor::setConfigDefaultValues()
{
  _refreshPeriod = 30;

  _shA = 0.0010418107149703;
  _shB = 0.0002249955839098;
  _shC = 0.0000003246246447;
  _shOrigin.source = ShSource::Default;
  _shOrigin.pointCount = 0;
  _shOrigin.time = 0;

  _ha.protocol = HaProtocol::Disabled;
  _ha.temperatureTimeout = 300;
  _ha.cboxProtocol = CBoxProtocol::Disabled;
  _ha.cboxTemperatureTimeout = 300;

  _ha.http.type = HaHttpType::HomeAssistant;
  _ha.http.hostname[0] = 0;
  _ha.http.tls = false;
  _ha.http.temperatureId = 0;
  _ha.http.secret[0] = 0;
  _ha.http.fibaro.username[0] = 0;
  _ha.http.homeassistant.entityId[0] = 0;
  _ha.http.cboxIp = 0;

  _ha.mqtt.hostname[0] = 0;
  _ha.mqtt.port = 1883;
  _ha.mqtt.username[0] = 0;
  _ha.mqtt.password[0] = 0;
  strcpy_P(_ha.mqtt.baseTopic, PSTR("$model$"));
  _ha.mqtt.hassDiscoveryEnabled = true;
  strcpy_P(_ha.mqtt.hassDiscoveryPrefix, PSTR("homeassistant"));
  _ha.mqtt.temperatureTopic[0] = 0;
  _ha.mqtt.isJSONPayload = false;
  _ha.mqtt.temperatureKey[0] = 0;
  _ha.mqtt.cboxT1Topic[0] = 0;
}

//------------------------------------------
// Parse JSON object into configuration properties
bool WPalaSensor::parseConfigJSON(JsonVariant json, bool fromWebPage /* = false */)
{
  parseField(json[F("rp")], _refreshPeriod);

  double shA = _shA, shB = _shB, shC = _shC;
  parseField(json[F("sha")], _shA);
  parseField(json[F("shb")], _shB);
  parseField(json[F("shc")], _shC);
  // where the coefficients come from: decided by the module, only read back from the saved file or a backup
  if (!fromWebPage)
  {
    parseField(json[F("shsrc")], _shOrigin.source);
    parseField(json[F("shpts")], _shOrigin.pointCount);
    parseField(json[F("shtime")], _shOrigin.time);
  }

  // coefficients typed in the settings page: the correction was for the previous ones
  if (fromWebPage && (_shA != shA || _shB != shB || _shC != shC))
  {
    _shOrigin.source = ShSource::Typed;
    _shOrigin.pointCount = 0;
    _shOrigin.time = nowEpoch();
    _stoveDelta = 0;
  }

  // Home Automation common
  parseField(json[F("haproto")], _ha.protocol);
  parseField(json[F("hatt")], _ha.temperatureTimeout);

  // HA HTTP common
  parseField(json[F("hahtype")], _ha.http.type);
  parseField(json[F("hahhost")], _ha.http.hostname);
  parseField(json[F("hahtls")], _ha.http.tls);
  parseField(json[F("hahtempid")], _ha.http.temperatureId);

  // HA HTTP Jeedom
  parseSecret(json[F("hahjak")], _ha.http.secret, fromWebPage);

  // HA HTTP Fibaro
  parseField(json[F("hahfuser")], _ha.http.fibaro.username);
  parseSecret(json[F("hahfpass")], _ha.http.secret, fromWebPage);

  // HA HTTP HomeAssistant
  parseField(json[F("hahhaei")], _ha.http.homeassistant.entityId);
  parseSecret(json[F("hahhallat")], _ha.http.secret, fromWebPage);

  // HA MQTT common
  parseField(json[F("hamtemptopic")], _ha.mqtt.temperatureTopic);
  parseField(json[F("hamtempisjson")], _ha.mqtt.isJSONPayload);
  parseField(json[F("hamtempkey")], _ha.mqtt.temperatureKey);

  // CBox common
  parseField(json[F("cbproto")], _ha.cboxProtocol);
  parseField(json[F("cbtt")], _ha.cboxTemperatureTimeout);

  // CBox HTTP
  parseIPField(json[F("cbhip")], _ha.http.cboxIp);

  // CBox MQTT
  parseField(json[F("cbmt1topic")], _ha.mqtt.cboxT1Topic);

  // MQTT common
  parseField(json[F("hamhost")], _ha.mqtt.hostname);
  parseField(json[F("hamport")], _ha.mqtt.port);
  parseField(json[F("hamu")], _ha.mqtt.username);

  parseSecret(json[F("hamp")], _ha.mqtt.password, fromWebPage);
  parseField(json[F("hambt")], _ha.mqtt.baseTopic);

  parseField(json[F("hamhassde")], _ha.mqtt.hassDiscoveryEnabled);
  parseField(json[F("hamhassdp")], _ha.mqtt.hassDiscoveryPrefix);

  return true;
}

//------------------------------------------
// Normalise and validate configuration — disable protocols with missing required fields
void WPalaSensor::validateConfig()
{
  // Port given with the HTTP hostname (host:port): must be 1 to 65535, otherwise removed (e.g. hand-edited backup)
  char *port = strchr(_ha.http.hostname, ':');
  if (port)
  {
    char *end;
    unsigned long value = strtoul(port + 1, &end, 10);
    if (!isdigit((unsigned char)port[1]) || *end || value < 1 || value > 65535)
      *port = '\0';
  }

  // Normalise HomeAssistant hostname: append ":8123" if no port is specified and TLS is off
  if (_ha.protocol == HaProtocol::Http && _ha.http.type == HaHttpType::HomeAssistant)
    if (_ha.http.hostname[0] && !strchr(_ha.http.hostname, ':') && !_ha.http.tls && (strlen(_ha.http.hostname) + 5 < sizeof(_ha.http.hostname) - 1))
      strcat(_ha.http.hostname, ":8123");

  // Disable HA protocol if required fields are missing
  switch (_ha.protocol)
  {
  case HaProtocol::Disabled:
    break;
  case HaProtocol::Http:
    switch (_ha.http.type)
    {
    case HaHttpType::Jeedom:
      if (!_ha.http.hostname[0] || !_ha.http.secret[0])
        _ha.protocol = HaProtocol::Disabled;
      break;
    case HaHttpType::Fibaro:
      if (!_ha.http.hostname[0])
        _ha.protocol = HaProtocol::Disabled;
      break;
    case HaHttpType::HomeAssistant:
      if (!_ha.http.hostname[0] || !_ha.http.homeassistant.entityId[0] || !_ha.http.secret[0])
        _ha.protocol = HaProtocol::Disabled;
      break;
    }
    break;
  case HaProtocol::Mqtt:
    if (!_ha.mqtt.hostname[0] || !_ha.mqtt.baseTopic[0] || !_ha.mqtt.temperatureTopic[0])
      _ha.protocol = HaProtocol::Disabled;
    break;
  }

  // Disable CBox protocol if required fields are missing
  switch (_ha.cboxProtocol)
  {
  case CBoxProtocol::Disabled:
    break;
  case CBoxProtocol::Http:
    if (!_ha.http.cboxIp)
      _ha.cboxProtocol = CBoxProtocol::Disabled;
    break;
  case CBoxProtocol::Mqtt:
    if (!_ha.mqtt.hostname[0] || !_ha.mqtt.baseTopic[0] || !_ha.mqtt.cboxT1Topic[0])
      _ha.cboxProtocol = CBoxProtocol::Disabled;
    break;
  }
}

//------------------------------------------
// Generate JSON from configuration properties
void WPalaSensor::fillConfigJSON(JsonVariant json, bool forSaveFile /* = false */)
{
  json["rp"] = _refreshPeriod;

  json[F("sha")] = serialized(String(_shA, 16));
  json[F("shb")] = serialized(String(_shB, 16));
  json[F("shc")] = serialized(String(_shC, 16));
  json[F("shsrc")] = static_cast<uint8_t>(_shOrigin.source);
  json[F("shpts")] = _shOrigin.pointCount;
  json[F("shtime")] = _shOrigin.time;

  // Home Automation common
  json[F("haproto")] = static_cast<uint8_t>(_ha.protocol);
  json[F("hatt")] = _ha.temperatureTimeout;

  // HA HTTP common
  json[F("hahtype")] = static_cast<uint8_t>(_ha.http.type);
  json[F("hahhost")] = _ha.http.hostname;
  json[F("hahtls")] = _ha.http.tls;
  json[F("hahtempid")] = _ha.http.temperatureId;

  // HA HTTP Jeedom
  fillSecret(json, F("hahjak"), _ha.http.secret, forSaveFile);

  // HA HTTP Fibaro
  json[F("hahfuser")] = _ha.http.fibaro.username;
  fillSecret(json, F("hahfpass"), _ha.http.secret, forSaveFile);

  // HA HTTP HomeAssistant
  json[F("hahhaei")] = _ha.http.homeassistant.entityId;
  fillSecret(json, F("hahhallat"), _ha.http.secret, forSaveFile);

  // HA MQTT common
  json[F("hamtemptopic")] = _ha.mqtt.temperatureTopic;
  json[F("hamtempisjson")] = _ha.mqtt.isJSONPayload;
  json[F("hamtempkey")] = _ha.mqtt.temperatureKey;

  // CBox common
  json[F("cbproto")] = static_cast<uint8_t>(_ha.cboxProtocol);
  json[F("cbtt")] = _ha.cboxTemperatureTimeout;

  // CBox HTTP
  json[F("cbhip")] = WifiMan::ipToCString(_ha.http.cboxIp);

  // CBox MQTT
  json[F("cbmt1topic")] = _ha.mqtt.cboxT1Topic;

  // MQTT common
  json[F("hamhost")] = _ha.mqtt.hostname;
  json[F("hamport")] = _ha.mqtt.port;
  json[F("hamu")] = _ha.mqtt.username;
  fillSecret(json, F("hamp"), _ha.mqtt.password, forSaveFile);
  json[F("hambt")] = _ha.mqtt.baseTopic;
  json[F("hamhassde")] = _ha.mqtt.hassDiscoveryEnabled;
  json[F("hamhassdp")] = _ha.mqtt.hassDiscoveryPrefix;
}

//------------------------------------------
// Generate JSON of application status
void WPalaSensor::fillStatusJSON(JsonVariant json)
{
  // Home automation connection status
  if (_ha.protocol == HaProtocol::Http)
    json[F("hahttplastrespcode")] = _haRequestResult;
  else if (_ha.protocol == HaProtocol::Mqtt)
    json[F("hamqttstatus")] = _mqttMan.getStateString();

  // Home Automation last temperature and age
  if (_ha.protocol != HaProtocol::Disabled)
  {
    char buf[10];
    json[F("halasttemp")] = dtostrf(_haTemperature, 0, 2, buf);
    json[F("halasttempage")] = ((millis() - _haTemperatureMillis) / 1000);
  }

  // WPalaControl/CBox connection status
  if (_ha.cboxProtocol == CBoxProtocol::Http)
    json[F("cboxhttplastrespcode")] = _stoveRequestResult;
  else if (_ha.cboxProtocol == CBoxProtocol::Mqtt)
    json[F("cboxmqttstatus")] = _mqttMan.getStateString();

  // WPalaControl/CBox last temperature and age
  if (_ha.cboxProtocol != CBoxProtocol::Disabled)
  {
    char buf[10];
    json[F("cboxlasttemp")] = dtostrf(_stoveTemperature, 0, 2, buf);
    json[F("cboxlasttempage")] = ((millis() - _stoveTemperatureMillis) / 1000);
    json[F("stovedelta")] = dtostrf(_stoveDelta, 0, 2, buf);
  }

  // if MQTT used add MQTT connection count and last disconnection reason
  if (_mqttMan.enabled())
    _mqttMan.fillStatusJSON(json);

  char buf[10];
  json[F("onewiretemp")] = dtostrf(_owTemperature, 0, 2, buf);
  json[F("onewiretempused")] = (_haTemperatureUsed ? F("No") : F("Yes"));
  json[F("pushedtemp")] = dtostrf(_pushedTemperature, 0, 2, buf);
  json[F("pushedtempage")] = ((millis() - _pushedTemperatureMillis) / 1000);
  json[F("dac")] = _dac.getValue();

  // seconds left before the calibration value is replaced by the real temperature (0: no calibration)
  uint16_t calibrationLeft = 0;
  if (_calibrating)
  {
    uint32_t elapsed = millis() - _calibrationMillis;
    if (elapsed < CALIBRATION_MAX_MS)
      calibrationLeft = (CALIBRATION_MAX_MS - elapsed + 999) / 1000; // rounded up: 0 only once the calibration is over
  }
  json[F("calibration")] = calibrationLeft;

  // automatic calibration (0 none, 1 running, 2 done, 3 failed): its progress, then its result until restart
  if (_autoCal.state != AutoCalState::Idle)
  {
    json[F("autocal")] = static_cast<uint8_t>(_autoCal.state);
    if (_autoCal.state == AutoCalState::Running)
    {
      json[F("autocalpoint")] = _autoCal.point + 1;
      json[F("autocaltarget")] = CAL_TARGETS[_autoCal.point];
      json[F("autocalleft")] = autoCalSecondsLeft();
    }
    else
    {
      json[F("autocalago")] = (millis() - _autoCal.endMillis) / 1000;
      if (_autoCal.state == AutoCalState::Failed)
        json[F("autocalfail")] = static_cast<uint8_t>(_autoCal.failure);
    }
  }

  // temperature the stove receives during the calibration: from the DAC value,
  // with the current Steinhart-Hart coefficients (none without DAC)
  if (calibrationLeft && _dac.getValue())
    json[F("calibrationtemp")] = dtostrf(shTemperature(_shA, _shB, _shC, dacResistance()), 0, 2, buf);
}

//------------------------------------------
// code to execute during initialization and reinitialization of the app
bool WPalaSensor::appInit(bool reInit /* = false */)
{
  // Init DAC (false if not connected, retried at each DAC write)
  _dacConnected = _dac.begin();
  // configure DAC EEPROM for next boot (will be set only if EEPROM value is not the same)
  setDac(20.0F, true);

  // (re)start MQTT (only stopped if MQTT is not used)
  _mqttMan.begin(_ha.protocol == HaProtocol::Mqtt || _ha.cboxProtocol == CBoxProtocol::Mqtt,
                 _ha.mqtt.hostname, _ha.mqtt.port, _ha.mqtt.username, _ha.mqtt.password, _ha.mqtt.baseTopic,
                 [this](bool) // first connection: nothing specific
                 { mqttConnectedCallback(); },
                 [this](char *topic, uint8_t *payload, unsigned int length)
                 { mqttMessageCallback(topic, payload, length); },
                 [this]()
                 { broadcastMqttStatus(); });

  // initialize run variables
  _haTemperatureMillis = millis(); // keep last received HA temperature fresh
  _haRequestResult = 0;
  _stoveTemperatureMillis = millis() - (1000 * _refreshPeriod); // delta is kept but will evolve only if a new value is received
  _stoveRequestResult = 0;

  // after the settings page's Save (reInit), a calibration in progress ends: the new configuration must apply
  if (reInit)
    endAutoCalibration(AutoCalFailure::SettingsSaved);
  stopCalibration();

  // flag to force refresh to see immediate result (init and reinit)
  _needRefresh = true;

  // restart the refresh period
  _lastRefreshMillis = millis();

  // publish update information (init and reinit) and restart the daily period
  _mqttUpdate.request();

  return _ds18b20.getReady();
}

//------------------------------------------
// code to register web request answer to the web server
void WPalaSensor::appInitWebServer(WebServer &server)
{
  // GetDAC
  server.on(F("/gdac"), HTTP_GET,
            [this, &server]()
            {
              // 0 when the DAC could not be read at startup (e.g. not connected): no resistance to compute
              if (!_dac.getValue())
              {
                server.send(500, F("text/html"), F("DAC not available"));
                return;
              }

              String dpJSON('{');
              dpJSON = dpJSON + F("\"res\":") + (((10400 * 4096) / _dac.getValue()) - 8200);
#if DEVELOPPER_MODE
              dpJSON = dpJSON + F(",\"dac\":") + _dac.getValue();
#endif
              dpJSON += '}';

              server.sendHeader(F("Cache-Control"), F("no-cache"));
              server.send(200, F("application/json"), dpJSON);
            });

  // SetDAC
  server.on(F("/sdac"), HTTP_POST,
            [this, &server]()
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
            });

  // Calibration state (settings page)
  server.on(F("/gcal"), HTTP_GET,
            [this, &server]()
            {
              JsonDocument json;
              fillCalibrationJSON(json);
              String payload;
              serializeJson(json, payload);
              server.sendHeader(F("Cache-Control"), F("no-cache"));
              server.send(200, F("application/json"), payload);
            });

  // register EventSource
  _sse.init(getAppIdChar(), server);
}

//------------------------------------------
// Run for application
void WPalaSensor::appRun()
{
  if (_mqttMan.enabled())
  {
    _mqttMan.loop();

    // publish Home Assistant discovery data when requested, then refresh
    if (_mqttHassDiscovery.needPublish() && mqttPublishHassDiscovery())
    {
      _mqttHassDiscovery.published();
      _needRefresh = true;
    }

    // publish update information when requested and once a day
    _mqttUpdate.run(_mqttMan);
  }

  runAutoCalibration();

  // calibration left unfinished (page closed...): back to the real temperature
  if (_calibrating && millis() - _calibrationMillis >= CALIBRATION_MAX_MS)
  {
    stopCalibration();
    _needRefresh = true;
  }

  // request a refresh every refreshPeriod seconds
  if (millis() - _lastRefreshMillis >= _refreshPeriod * 1000UL)
  {
    _lastRefreshMillis += _refreshPeriod * 1000UL;
    _needRefresh = true;
  }

  if (_needRefresh)
  {
    _needRefresh = false;
    refresh();
  }
}

//------------------------------------------
// Constructor
WPalaSensor::WPalaSensor() : Application(CustomApp), _ds18b20(ONEWIRE_BUS_PIN), _dac(0x60)
{
  // Init I2c for DAC
  Wire.begin();

  for (CalPoint &point : _calPoints)
    point = {0, NAN};
}