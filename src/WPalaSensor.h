#ifndef WPalaSensor_h
#define WPalaSensor_h

#include "Main.h"
#include "base/WifiMan.h"
#include "base/MQTTMan.h"
#include "base/SSEServer.h"
#include "base/Application.h"

#ifdef ESP8266
#include <ESP8266HTTPClient.h>
#else
#include <HTTPClient.h>
#endif
#include <SPI.h>
#include <math.h>
#include "SingleDS18B20.h"
#include "SteinhartHart.h"
#include <MCP4725.h>

class WPalaSensor : public Application
{
private:
  // -------------------- HomeAutomation Classes --------------------

  enum class HaHttpType : uint8_t
  {
    Jeedom = 0,
    Fibaro = 1,
    HomeAssistant = 2
  };

  enum class HaProtocol : uint8_t
  {
    Disabled = 0,
    Http = 1,
    Mqtt = 2
  };

  enum class CBoxProtocol : uint8_t
  {
    Disabled = 0,
    Http = 1,
    Mqtt = 2
  };

  struct HTTP
  {
    HaHttpType type;
    char hostname[64 + 1];
    bool tls;
    int temperatureId;
    char secret[183 + 1]; // store Home Assistant long lived access token or Jeedom API key or Fibaro password

    struct
    {
      char username[64 + 1];
    } fibaro;

    struct
    {
      char entityId[64 + 1];
    } homeassistant;

    uint32_t cboxIp;
  };

  struct MQTT
  {
    char hostname[64 + 1];
    uint16_t port;
    char username[32 + 1];
    char password[64 + 1];
    char baseTopic[64 + 1];
    bool hassDiscoveryEnabled;
    char hassDiscoveryPrefix[32 + 1];

    char temperatureTopic[64 + 1];
    bool isJSONPayload;
    char temperatureKey[16 + 1];

    char cboxT1Topic[32 + 1];
  };

  struct HomeAutomation
  {
    HaProtocol protocol;
    uint16_t temperatureTimeout;
    CBoxProtocol cboxProtocol;
    uint16_t cboxTemperatureTimeout;

    HTTP http;
    MQTT mqtt;
  };

  // --------------------

  uint16_t _refreshPeriod;
  // Steinhart-Hart coefficient A
  double _shA;
  // Steinhart-Hart coefficient B
  double _shB;
  // Steinhart-Hart coefficient C
  double _shC;
  enum class ShSource : uint8_t
  {
    Default = 0,
    Automatic = 1,
    Manual = 2,
    Typed = 3,
    Earlier = 4 // non-default values from a configuration saved before the origin existed
  };
  // where the coefficients come from (shown by the settings page)
  struct
  {
    ShSource source;    // Default, Automatic, Manual, Typed or Earlier
    uint8_t pointCount; // measured points they were calculated from (0: not from a calibration)
    uint32_t time;      // time of the calibration or of the change (epoch, 0: unknown)
  } _shOrigin;
  HomeAutomation _ha;

  // Run variables

  SingleDS18B20 _ds18b20;
  MCP4725 _dac;
  bool _dacConnected = false;

  bool _needRefresh = false;
  unsigned long _lastRefreshMillis = 0;
  // calibration: the DAC keeps the value set from the calibration panel (/scal) and the refresh is paused,
  // until the panel ends it, the configuration is saved or CALIBRATION_MAX_MS passed since the last calibration request
  static constexpr uint32_t CALIBRATION_MAX_MS = 10UL * 60 * 1000;
  bool _calibrating = false;
  unsigned long _calibrationMillis = 0; // last calibration request

  // calibration points: the temperatures sent to the stove (10°, 20° and 30° required for a manual calibration)
  static constexpr uint8_t CAL_POINTS = 7;
  static_assert(CAL_POINTS <= SH_FIT_MAX_POINTS, "shFit takes at most SH_FIT_MAX_POINTS points");
  static const float CAL_TARGETS[CAL_POINTS];
  struct CalPoint
  {
    double resistance; // emulated thermistor resistance sent (0: not sent)
    float stove;       // temperature the stove measured (NaN: not measured)
  };
  CalPoint _calPoints[CAL_POINTS];

  // last calibration result, kept until restart: one row per point used
  struct CalResult
  {
    ShSource kind;     // Automatic or Manual
    uint8_t count = 0; // points (0: no result yet)
    float target[CAL_POINTS];
    float stove[CAL_POINTS];
    float errorBefore[CAL_POINTS]; // stove - previous coefficients
    float errorNow[CAL_POINTS];    // stove - new coefficients
  } _calResult;

  // automatic calibration: sends each point, reads T1 from the WPalaControl/ConnectionBox until it is stable
  enum class AutoCalState : uint8_t
  {
    Idle = 0,
    Running = 1,
    Done = 2,
    Failed = 3
  };
  enum class AutoCalFailure : uint8_t
  {
    None = 0,
    NoAnswer = 1,      // WPalaControl/ConnectionBox not answering
    StoveOn = 2,       // stove not off
    NotMoving = 3,     // T1 doesn't follow the temperature sent
    TooFar = 4,        // T1 more than 5° from the temperature sent
    NotStable = 5,     // T1 not stable after 3 minutes
    BadFit = 6,        // points don't fit a usable curve
    Ended = 7,         // ended from the settings page
    SettingsSaved = 8, // settings saved during the calibration
    NoDac = 9          // DAC not connected
  };
  static constexpr uint32_t AUTOCAL_READ_PERIOD_MS = 5000;    // T1 read period
  static constexpr uint32_t AUTOCAL_MIN_POINT_MS = 60000;     // minimum time per point
  static constexpr uint32_t AUTOCAL_STABLE_MS = 30000;        // T1 within 0.1° (one step) for this time: point measured (its average)
  static constexpr uint32_t AUTOCAL_MAX_POINT_MS = 180000;    // T1 not stable after this time: abort
  static constexpr uint32_t AUTOCAL_POINT_ESTIMATE_MS = 90000; // usual time per point, for the time left
  struct
  {
    AutoCalState state = AutoCalState::Idle;
    AutoCalFailure failure = AutoCalFailure::None;
    uint32_t ip = 0;
    uint8_t point = 0;
    unsigned long pointMillis = 0;       // start of the current point
    unsigned long lastReadMillis = 0;    // last T1 read
    unsigned long stableSinceMillis = 0; // since when T1 stays within 0.1° of stableT1
    unsigned long endMillis = 0;         // end of the calibration
    float firstT1 = NAN;                 // first T1 of the point
    float stableT1 = NAN;                // T1 when it started to hold
    float stableSum = 0;                 // sum of the T1 read since stableSinceMillis, for their average
    uint8_t stableCount = 0;             // and their count
    float t1 = NAN;                      // last T1 read
    uint8_t readFailures = 0;            // failed T1 reads in a row
  } _autoCal;

  MqttUpdate _mqttUpdate;
  MqttHassDiscovery _mqttHassDiscovery;

  // Used in refresh method for logic and calculation

  // to avoid delta calculation on first call (then 20° is applied at first call and then delta is calculated at least during 2nd call)
  bool _firstRefreshTick = true;

  float _haTemperature = 20.0;
  unsigned long _haTemperatureMillis = 0;
  int _haRequestResult = 0;
  float _owTemperature = 0.0;
  bool _haTemperatureUsed = false;
  float _lastTemperatureUsed = 20.0;

  float _stoveTemperature = 20.0;
  unsigned long _stoveTemperatureMillis = 0;
  int _stoveRequestResult = 0;

  float _stoveDelta = 0.0;
  float _pushedTemperature = 20.0;
  unsigned long _pushedTemperatureMillis = 0;

  MQTTMan _mqttMan;
  SSEServer _sse;

  static float roundTenth(float v);
  static uint32_t nowEpoch();
  void setDac(float temperature, bool EEPROM = false);
  void setDac(int resistance, bool EEPROM = false);
  void setDacValue(int value, bool EEPROM = false);
  void fetchHaTemperatureHttp();
  bool cboxGet(uint32_t ip, const __FlashStringHelper *command, const __FlashStringHelper *key, float &value, int *httpCode = nullptr);
  void fetchCBoxTemperatureHttp();
  void refresh();

  // calibration (WPalaSensorCalibration.cpp)
  void startCalibration();
  void stopCalibration();
  double dacResistance();
  int8_t calPointIndex(float temperature);
  bool fitCalibration(ShSource kind, String &error);
  void startAutoCalibration(uint32_t ip, String &error);
  void startAutoCalPoint();
  void runAutoCalibration();
  void endAutoCalibration(AutoCalFailure failure = AutoCalFailure::None);
  uint16_t autoCalSecondsLeft();
  void fillCalibrationJSON(JsonVariant json);
  void handleScal(WebServer &server);

  void broadcastMqttStatus();
  void mqttConnectedCallback();
  void mqttMessageCallback(char *topic, uint8_t *payload, unsigned int length);
  bool mqttPublishHassDiscovery();
  void mqttAddHassEntities(HassDevice &hassDevice) override;

  void setConfigDefaultValues();
  bool parseConfigJSON(JsonVariant json, bool fromWebPage = false);
  void validateConfig() override;
  void fillConfigJSON(JsonVariant json, bool forSaveFile = false);
  void fillStatusJSON(JsonVariant json);
  bool appInit(bool reInit = false);
  void appInitWebServer(WebServer &server);
  void appRun();

public:
  WPalaSensor();
};

#endif
