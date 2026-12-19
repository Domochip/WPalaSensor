#include "WPalaSensor.h"

float WPalaSensor::roundTenth(float v) { return round(v * 10.0f) / 10.0f; }

// Temperature range the simulator can send to the stove: below 0°C the stove reads 0°C,
// above 65°C (DAC code 4000) the MCP4725 output is no longer accurate (near its supply rail)
static constexpr float ROOM_TEMPERATURE_MIN = 0.0f;
static constexpr float ROOM_TEMPERATURE_MAX = 65.0f;

// Default Steinhart-Hart coefficients (NTC10K of the stove)
static constexpr double SH_DEFAULT_A = 0.0010418107149703;
static constexpr double SH_DEFAULT_B = 0.0002249955839098;
static constexpr double SH_DEFAULT_C = 0.0000003246246447;

// Emulated thermistor resistance limit (ohms): the DAC already gives its minimum (1) above about 21 MΩ, and 8200 + resistance stays far from int overflow
static constexpr int MAX_RESISTANCE = 100000000;

// Current time (epoch), 0 until the time is known
uint32_t WPalaSensor::nowEpoch()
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
// 4095 is the DAC maximum and 0 would mean an infinite emulated resistance (see dacResistance)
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
  // else if Stove feedback is disabled (no correction without it) or its temperature is too old (older than timeout) then reset delta
  // (the coefficients changing resets it too: calibration saved or coefficients typed in)
  else if (_ha.cboxProtocol == CBoxProtocol::Disabled || (millis() - _stoveTemperatureMillis) >= (uint32_t)_ha.cboxTemperatureTimeout * 1000)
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

  //
  // Calibration sensor: automatic calibration running or failed, otherwise whether the coefficients come from a calibration
  // (built field by field: the template's quotes need no escaping)
  //
  json.clear();
  json[F("default_entity_id")] = F("sensor." CUSTOM_APP_MODEL "_calibration");
  json[F("entity_category")] = F("diagnostic");
  json[F("icon")] = F("mdi:thermometer-check");
  json[F("name")] = F("Calibration");
  json[F("object_id")] = F(CUSTOM_APP_MODEL "_calibration");
  json[F("state_topic")] = F("~/App");
  json[F("value_template")] = F("{% set a = value_json.autocal | default(0) | int %}"
                                "{% set f = {1:'the WPalaControl/ConnectionBox stopped answering',2:'the stove was turned on',"
                                "3:'the stove temperature did not follow',4:'the stove temperature was more than 5 degrees off',"
                                "5:'the stove temperature did not settle',6:'unusable measurements',"
                                "8:'settings saved during the calibration',9:'DAC not connected'} %}"
                                "{% if a == 1 %}Running · {{ value_json.autocalpoint }} of 7"
                                "{% elif a == 3 and value_json.autocalfail | int != 7 %}Failed: {{ f.get(value_json.autocalfail | int, 'stopped') }}"
                                "{% else %}{{ {1:'Calibrated (automatic)',2:'Calibrated (manual)',3:'Typed in'}.get(value_json.shsrc | int, 'Not calibrated') }}{% endif %}");
  hassDevice.addEntity(json, F("sensor"), F("Calibration"));
}

//------------------------------------------
// Used to initialize configuration properties to default values
void WPalaSensor::setConfigDefaultValues()
{
  _refreshPeriod = 30;

  _shA = SH_DEFAULT_A;
  _shB = SH_DEFAULT_B;
  _shC = SH_DEFAULT_C;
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

    // saved before the origin existed (firmware update, old backup): default values, or values set with an earlier firmware
    if (!json[F("shsrc")].is<JsonVariant>() && (json[F("sha")].is<JsonVariant>() || json[F("shb")].is<JsonVariant>() || json[F("shc")].is<JsonVariant>()))
    {
      auto same = [](double value, double reference)
      { return fabs(value - reference) <= 1e-9 * fabs(reference); };
      bool defaults = same(_shA, SH_DEFAULT_A) && same(_shB, SH_DEFAULT_B) && same(_shC, SH_DEFAULT_C);
      _shOrigin.source = defaults ? ShSource::Default : ShSource::Earlier;
      _shOrigin.pointCount = 0;
      _shOrigin.time = 0;
    }
  }

  // Settings page: its Save sends the coefficients too, whatever was changed, rounded to the 16 decimals it shows.
  // A coefficient counts as typed only if it differs by more than that rounding (up to 0.5e-16; changing the 16th
  // decimal is 1e-16): otherwise a calibration would turn into "Typed in" at the next Save of any setting
  auto typed = [](double value, double previous)
  { return fabs(value - previous) > 0.75e-16; };
  if (fromWebPage && !typed(_shA, shA) && !typed(_shB, shB) && !typed(_shC, shC))
  {
    // not typed: the coefficients stay as they were, with their full precision
    _shA = shA;
    _shB = shB;
    _shC = shC;
  }
  else if (fromWebPage)
  {
    // typed: they come from the user, and the correction was for the previous ones
    _shOrigin.source = ShSource::Typed;
    _shOrigin.pointCount = 0;
    _shOrigin.time = nowEpoch();
    _stoveDelta = 0;
    // an earlier automatic calibration's result no longer applies (one in progress is ended by appInit: settings saved)
    if (_autoCal.state != AutoCalState::Running)
      _autoCal.state = AutoCalState::Idle;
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

  // where the coefficients come from (0 default, 1 automatic, 2 manual, 3 typed in, 4 earlier firmware): Home Assistant Calibration sensor
  json[F("shsrc")] = static_cast<uint8_t>(_shOrigin.source);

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
  // Calibration actions (settings page)
  server.on(F("/scal"), HTTP_POST,
            [this, &server]()
            { handleScal(server); });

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

//------------------------------------------
// Custom Application object, used by Main.cpp only through Application
static WPalaSensor custom;
Application &customApp = custom;