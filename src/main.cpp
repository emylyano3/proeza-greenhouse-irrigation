#include <ESP8266WiFi.h>
#include <ESPDomotic.h>
#include <time.h>
#include <string>
#include <sstream>
#include <Adafruit_Sensor.h>
#include <DHT.h>
#include <DHT_U.h>

/*
HEAP Improvement https://learn.adafruit.com/memories-of-an-arduino/optimizing-sram
Avoid String https://hackingmajenkoblog.wordpress.com/2016/02/04/the-evils-of-arduino-strings/
*/

void setup();
void loop();
void initializeScheduling();
bool saveCronConf(uint8_t cronNo);
void loadCronConf(uint8_t cronNo);
void updateCronField(uint8_t cronNo, uint8_t index, const char* value);
void checkIrrigation();
bool isTimeToCheckSchedule ();
bool isTimeToIrrigate ();
void receiveMqttMessage(char* topic, uint8_t* payload, unsigned int length);
void updateCronCommand(char* topic, unsigned char* payload, unsigned int length);
bool changeStateCommand(char* topic, unsigned char* payload, unsigned int length);
void publishCronField(uint8_t cronNo, uint8_t fieldNo);
void publishCronState();
bool isValidCronValue(uint8_t fieldNo, const char* value);
void publishCronEnabled(uint8_t cronNo);
void updateCronEnableCommand(uint8_t cronNo, unsigned char* payload, unsigned int length);
bool cronMatches(uint8_t cronNo, struct tm* ptm, const char* mon, const char* dow);
void publishModuleState();
void publishChannelTimer(Channel *channel);
void publishChannelTimers();
void handleChannelTimerCommand(const std::string& receivedTopic);
void loadPulseConf();
bool savePulseConf();
void publishPulseConf();
void updatePulseCommand(const char* topic, unsigned char* payload, unsigned int length);
void updatePulses();
void waitUpdatingPulses(unsigned long millisToWait);

void initSensor();
void publishSensorData();
bool isTimeToReadSensor();
void publishValue(const char* name, float value, Channel *channel);

/* Constants */
const char* DAYS_OF_WEEK[]    = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
const char* MONTHS_OF_YEAR[]  = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DIC"};

typedef char* tCron[6];

/* Crons management */
const char*   CRONS_CONF_FILES[]      = {"CRON_0.conf", "CRON_1.conf", "CRON_2.conf"};
const size_t  CRON_FIELD_STRING_SIZE  = CRON_FIELD_SIZE + 1;
const size_t  CRON_FIELDS             = 6;
const char*   CRON_FIELDS_NAMES[]     = {"SEC", "MIN", "HOU", "DOM", "MON", "DOW"};
const char*   CRON_ENABLE_TOPIC       = "enable"; // command/cron/<n>/enable and feedback/cron/<n>/enable

const char* MODULE_TYPE               = "irrigation";

/* Irrigation control */
tCron           _irrCronExpressions[MAX_CRONS] = {
  {new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE]}, // 3 + 1 (max field length + '\0')
  {new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE]},
  {new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE], new char[CRON_FIELD_STRING_SIZE]}
};
bool            _cronEnabled[MAX_CRONS] = {false}; // a disabled cron is never evaluated by the scheduler
bool            _cronsLoaded          = false; // true once crons were read from flash (before that, expressions hold garbage)
bool            _irrigating           = false;
uint8_t         _currChannel          = 0;
unsigned long   _irrLastScheduleCheck = -TIMER_CHECK_THRESHOLD_SECONDS * 1000;

/* Channels control */
#ifdef NODEMCUV2
const uint8_t CHANNEL_A_PIN = D1;
const uint8_t CHANNEL_B_PIN = D2;
const uint8_t CHANNEL_C_PIN = D4;
const uint8_t CHANNEL_D_PIN = D5;
const uint8_t SENSOR_PIN    = D6;
const uint8_t LED_PIN       = D7;
// TODO Define pin consts in configuration file (ini file)
#elif ESP12
const uint8_t CHANNEL_A_PIN = 2;
const uint8_t CHANNEL_B_PIN = 4;
const uint8_t CHANNEL_C_PIN = 5;
const uint8_t CHANNEL_D_PIN = 16;
const uint8_t SENSOR_PIN    = 14;
const uint8_t LED_PIN       = 13;
#endif

  // Id, Name, pin, state, timer 
Channel       _channelA ("A", "channel_A", CHANNEL_A_PIN, OUTPUT, HIGH, CHANNEL_DEFAULT_TIMER_SECONDS * 1000);
Channel       _channelB ("B", "channel_B", CHANNEL_B_PIN, OUTPUT, HIGH, CHANNEL_DEFAULT_TIMER_SECONDS * 1000);
Channel       _channelC ("C", "channel_C", CHANNEL_C_PIN, OUTPUT, HIGH, CHANNEL_DEFAULT_TIMER_SECONDS * 1000);
Channel       _channelD ("D", "channel_D", CHANNEL_D_PIN, OUTPUT, HIGH, CHANNEL_DEFAULT_TIMER_SECONDS * 1000);
Channel       _sensorChannel ("dht22", "sensor", SENSOR_PIN, INPUT, LOW);

/* Pulsed irrigation
   While a channel is open (logical state LOW) its valve is driven in pulses: PULSE_ON open, PULSE_OFF closed, starting
   with an open pulse that lasts PULSE_FIRST_PERCENT of PULSE_ON. This keeps the line pressure from peaking (water spraying out of the beds). The logical channel
   state, its feedback and its timer are untouched: the library still closes the channel when the timer is up, so the
   whole pulse sequence always fits inside the channel timer. A zero on/off time means continuous irrigation. */
#ifndef PULSE_DEFAULT_ON_MILLIS
#define PULSE_DEFAULT_ON_MILLIS 2000
#endif
#ifndef PULSE_DEFAULT_OFF_MILLIS
#define PULSE_DEFAULT_OFF_MILLIS 1000
#endif
#ifndef PULSE_FIRST_PERCENT
#define PULSE_FIRST_PERCENT 150 // the opening pulse is 50% longer than the rest
#endif
const char*   PULSE_CONF_FILE         = "PULSE.conf";
const char*   PULSE_TOPIC_ON          = "on";  // command/pulse/on and feedback/pulse/on (seconds)
const char*   PULSE_TOPIC_OFF         = "off"; // command/pulse/off and feedback/pulse/off (seconds)
const unsigned long PULSE_MAX_MILLIS  = 60000;
const unsigned long PULSE_STEP_MILLIS = 20;    // pulse edges resolution while waiting between loops
Channel*      PULSED_CHANNELS[]       = {&_channelA, &_channelB, &_channelC}; // D is the auxiliary line, not nozzles
const size_t  PULSED_CHANNELS_COUNT   = sizeof(PULSED_CHANNELS) / sizeof(PULSED_CHANNELS[0]);
unsigned long _pulseOnMillis          = PULSE_DEFAULT_ON_MILLIS;
unsigned long _pulseOffMillis         = PULSE_DEFAULT_OFF_MILLIS;
unsigned long _pulseStart[PULSED_CHANNELS_COUNT]  = {0}; // when the channel was seen open; 0 = closed
bool          _pulseValveClosed[PULSED_CHANNELS_COUNT] = {false}; // true while in the closed phase of a pulse
DHT_Unified   _temperatureSensor(SENSOR_PIN, DHT22);

ESPDomotic _domoticModule;
uint32_t   _sensorReadThreshold;
uint32_t   _lastSensorRead;

template <typename T> void debug(T t) {
  Serial.println(t);
}

 /* recursive variadic function */
template<typename T, typename... Args> void debug(T t, Args... args) {
  Serial.print(t);
  Serial.print(" ");
  debug(args...) ;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  debug(F("Starting module"));
  std::ostringstream s;
  s << "Proeza irrigation " << ESP.getChipId();
  std::string chipname(s.str());
  _domoticModule.setPortalSSID(chipname.c_str());
  _domoticModule.setFeedbackPin(LED_PIN);
  _domoticModule.setMqttMessageCallback(receiveMqttMessage);
  // Every (re)connection to the broker republishes the cron state and the channel timers, so the home automation always
  // knows the real config
  _domoticModule.setMqttConnectionCallback(publishModuleState);
  _domoticModule.setConfigPortalTimeout(CONFIG_PORTAL_TIMEOUT);
  _domoticModule.setWifiConnectTimeout(WIFI_CONNECT_TIMEOUT);
  _domoticModule.setConfigFileSize(CONFIG_FILE_SIZE);
  _domoticModule.setModuleType(MODULE_TYPE);
  _domoticModule.addChannel(&_channelA);
  _domoticModule.addChannel(&_channelB);
  _domoticModule.addChannel(&_channelC);
  _domoticModule.addChannel(&_channelD);
  _domoticModule.init();
  debug(F("Connected to wifi network. Local IP"), WiFi.localIP());
  configTime(TIMEZONE * 3600, 0, "ar.pool.ntp.org", "br.pool.ntp.org", "cl.pool.ntp.org"); // argentina, brazil, chile
  debug(F("Waiting for time..."));
  time_t now;
  while (!(now = time(nullptr))) {
    delay(500);
  }
  Serial.printf("Current time: %s", ctime(&now));
  initializeScheduling();
  loadPulseConf();
  initSensor();
}

void initializeScheduling () {
  debug(F("Initializing scheduling"));
  for (uint8_t cronNo = 0; cronNo < MAX_CRONS; ++cronNo) {
    loadCronConf(cronNo);
  }
  _cronsLoaded = true;
  // The broker connection may have been established before the crons were loaded (callback skipped it), so cover that case
  if (_domoticModule.getMqttClient()->connected()) {
    publishCronState();
  }
}

void initSensor() {
  _temperatureSensor.begin();
  sensor_t sensor;
  _temperatureSensor.temperature().getSensor(&sensor);
  _sensorReadThreshold = max(sensor.min_delay / 1000, SENSE_THRESHOLD_SECONDS * 1000);
  debug("Sensor read delay:", _sensorReadThreshold);
}

void loop() {
  _domoticModule.loop();
  checkIrrigation();
  publishSensorData();
  waitUpdatingPulses(LOOP_DELAY);
}

// Same pause the loop always had, but the pulse edges are evaluated every few millis instead of once per loop
void waitUpdatingPulses(unsigned long millisToWait) {
  unsigned long start = millis();
  do {
    updatePulses();
    delay(PULSE_STEP_MILLIS);
  } while (millis() - start < millisToWait);
}

void updatePulses() {
  bool pulsing = _pulseOnMillis > 0 && _pulseOffMillis > 0;
  for (size_t i = 0; i < PULSED_CHANNELS_COUNT; ++i) {
    Channel *channel = PULSED_CHANNELS[i];
    if (channel->state != LOW) {
      // Closed: the library already wrote the pin when it closed the channel
      _pulseStart[i] = 0;
      _pulseValveClosed[i] = false;
      continue;
    }
    unsigned long now = millis();
    if (_pulseStart[i] == 0) {
      _pulseStart[i] = now == 0 ? 1 : now;
    }
    // The opening pulse lasts PULSE_FIRST_PERCENT of a regular one (the line starts empty), then: off, on, off, on...
    unsigned long elapsed = now - _pulseStart[i];
    unsigned long firstPulse = _pulseOnMillis * PULSE_FIRST_PERCENT / 100;
    bool closePhase = pulsing && elapsed >= firstPulse
                      && (elapsed - firstPulse) % (_pulseOnMillis + _pulseOffMillis) < _pulseOffMillis;
    if (closePhase != _pulseValveClosed[i]) {
      _pulseValveClosed[i] = closePhase;
      digitalWrite(channel->pin, closePhase ? HIGH : LOW);
    }
  }
}

void publishSensorData() {
  if (isTimeToReadSensor()) {
    _lastSensorRead = millis();
    sensors_event_t event;
    _temperatureSensor.temperature().getEvent(&event);
    publishValue("temperature", event.temperature, &_sensorChannel);
    debug("Temperature: ", event.temperature);
    _temperatureSensor.humidity().getEvent(&event);
    publishValue("humidity", event.relative_humidity, &_sensorChannel);
    debug("Humidity: ", event.relative_humidity);
  }
}

bool isTimeToReadSensor() {
  return _lastSensorRead + _sensorReadThreshold < millis();
}

void publishValue(const char* name, float value, Channel *channel) {
    if (!isnan(value)) {
        _domoticModule.getMqttClient()->publish(
            _domoticModule.getChannelTopic(channel, name).c_str(), 
            String(value).c_str());
    }
}

void checkIrrigation() {
  if (!_irrigating) {
    if (isTimeToCheckSchedule()) {
      if (isTimeToIrrigate()) {
        debug(F("Irrigation sequence started"));
        _irrigating = true;
        _currChannel = 0;
        _domoticModule.getMqttClient()->publish(_domoticModule.getStationTopic("feedback/state").c_str(), "1");
      }
    }
  } else {
    if (_currChannel >= _domoticModule.getChannelsCount()) {
      debug(F("No more channels to process. Stoping irrigation sequence."));
      _irrigating = false;
      _domoticModule.getMqttClient()->publish(_domoticModule.getStationTopic("feedback/state").c_str(), "0");
    } else {
      Channel *channel = _domoticModule.getChannel(_currChannel);
      if (!channel->isEnabled()) {
        debug(F("Channel is disabled, going to next one."), channel->name);
        ++_currChannel;
      } else {
        if (channel->state == HIGH) {
          debug(F("Openning channel"), channel->name);
          _domoticModule.updateChannelState(channel, LOW);
        } else {
           if (channel->timeIsUp()) {
            debug(F("Closing channel"), channel->name);
            _domoticModule.updateChannelState(channel, HIGH);
            _currChannel++;
            delay(CLOSE_VALVE_DELAY);
          }
        }
      }
    }
  }
}

bool isTimeToCheckSchedule () {
  bool isTime = _irrLastScheduleCheck + TIMER_CHECK_THRESHOLD_SECONDS * 1000 < millis();
  _irrLastScheduleCheck = isTime ? millis() : _irrLastScheduleCheck;
  return isTime;
}

// True when the cron expression matches the given moment. Whether the cron is enabled is up to the caller.
bool cronMatches(uint8_t cronNo, struct tm* ptm, const char* mon, const char* dow) {
  bool tti = true;
  tti &= _irrCronExpressions[cronNo][1][0] == '*' 
                    || atoi(_irrCronExpressions[cronNo][1]) == ptm->tm_min 
                    || (  
                        ptm->tm_min > atoi(_irrCronExpressions[cronNo][1]) 
                        && 
                        ptm->tm_min - (TIMER_CHECK_THRESHOLD_SECONDS / 60) <= atoi(_irrCronExpressions[cronNo][1])
                      ); // Minute
  tti &= _irrCronExpressions[cronNo][2][0] == '*' 
                    || atoi(_irrCronExpressions[cronNo][2]) == ptm->tm_hour; // Hour
  tti &= _irrCronExpressions[cronNo][3][0] == '*' 
                    || atoi(_irrCronExpressions[cronNo][3]) == ptm->tm_mday; // Day of month
  tti &= _irrCronExpressions[cronNo][4][0] == '*' 
                    || strncasecmp(mon, _irrCronExpressions[cronNo][4], CRON_FIELD_SIZE) == 0 
                    || atoi(_irrCronExpressions[cronNo][4]) == ptm->tm_mon + 1; // Month
  tti &= _irrCronExpressions[cronNo][5][0] == '?'
                    || strncasecmp(dow, _irrCronExpressions[cronNo][5], CRON_FIELD_SIZE) == 0
                    || atoi(_irrCronExpressions[cronNo][5]) == ptm->tm_wday + 1; // Day of week
  return tti;
}
bool isTimeToIrrigate () {
  debug(F("Checking if it is time to start irrigation"));
  time_t now = time(nullptr);
  Serial.printf("Current time: %s", ctime(&now));
  struct tm * ptm = localtime(&now);
  const char* mon = ptm->tm_mon < 12 ? MONTHS_OF_YEAR[ptm->tm_mon] : "";
  const char* dow = ptm->tm_wday < 7 ? DAYS_OF_WEEK[ptm->tm_wday] : "";
  // Evaluates cron at minute level. Seconds granularity is not needed for irrigarion scheduling.
  boolean tti = false;
  for (uint8_t cronNo = 0; cronNo < MAX_CRONS && !tti; ++cronNo) {
    debug(F("Checking cron"), cronNo);
    tti = _cronEnabled[cronNo] && cronMatches(cronNo, ptm, mon, dow);
  }
  debug(F("IS TTI?"), tti ? "YES" : "NO");
  return tti;
}

void receiveMqttMessage(char* topic, unsigned char* payload, unsigned int length) {
  debug(F("MQTT message on topic"), topic);
  // Station topic
  std::string receivedTopic = std::string(topic);
  if (receivedTopic.find(_domoticModule.getStationTopic("command/cron/").c_str()) != std::string::npos) {
    updateCronCommand(topic, payload, length);
  } else if (receivedTopic.find(_domoticModule.getStationTopic("command/pulse/").c_str()) != std::string::npos) {
    updatePulseCommand(topic, payload, length);
  } else if (receivedTopic.find(_domoticModule.getStationTopic("command/state").c_str()) != std::string::npos) {
    changeStateCommand(topic, payload, length);
    _domoticModule.getMqttClient()->publish(_domoticModule.getStationTopic("feedback/state").c_str(), _irrigating ? "1" : "0");
  } else {
    handleChannelTimerCommand(receivedTopic);
  }
}

// The library already applied (and saved) the new timer before this callback runs; here it is only echoed back, retained.
void handleChannelTimerCommand(const std::string& receivedTopic) {
  for (uint8_t i = 0; i < _domoticModule.getChannelsCount(); ++i) {
    Channel *channel = _domoticModule.getChannel(i);
    if (receivedTopic == _domoticModule.getChannelTopic(channel, "command/timer").c_str()) {
      publishChannelTimer(channel);
      return;
    }
  }
}

void publishModuleState() {
  publishChannelTimers();
  publishCronState();
  publishPulseConf();
}

// Payload in seconds (decimals allowed, e.g. "1.5"), from 0 to 60. 0 on either value means continuous irrigation.
void updatePulseCommand(const char* topic, unsigned char* payload, unsigned int length) {
  const char* field = topic + _domoticModule.getStationTopic("command/pulse/").length();
  bool isOn = strcmp(field, PULSE_TOPIC_ON) == 0;
  if (!isOn && strcmp(field, PULSE_TOPIC_OFF) != 0) {
    debug(F("Invalid pulse topic"), topic);
    return;
  }
  char value[8] = {'\0'};
  char* end = value;
  if (length > 0 && length < sizeof(value)) {
    memcpy(value, payload, length); // payload is not guaranteed to be null terminated
  }
  double seconds = strtod(value, &end);
  if (end != value && *end == '\0' && seconds >= 0 && seconds * 1000 <= PULSE_MAX_MILLIS) {
    unsigned long millisValue = (unsigned long) (seconds * 1000 + 0.5);
    unsigned long &target = isOn ? _pulseOnMillis : _pulseOffMillis;
    if (millisValue != target) {
      target = millisValue;
      savePulseConf();
    }
  } else {
    debug(F("Invalid pulse value rejected for"), topic);
  }
  // Always answer with the real values: confirms an accepted change and makes subscribers revert a rejected one
  publishPulseConf();
}

// Retained for the same reason as the cron fields and channel timers
void publishPulseConf() {
  _domoticModule.getMqttClient()->publish((_domoticModule.getStationTopic("feedback/pulse/") + PULSE_TOPIC_ON).c_str(),
                                          String(_pulseOnMillis / 1000.0, 1).c_str(), true);
  _domoticModule.getMqttClient()->publish((_domoticModule.getStationTopic("feedback/pulse/") + PULSE_TOPIC_OFF).c_str(),
                                          String(_pulseOffMillis / 1000.0, 1).c_str(), true);
}

// Conf format: "<on millis> <off millis>"
void loadPulseConf() {
  char* conf = _domoticModule.getConf(PULSE_CONF_FILE);
  if (conf) {
    debug(F("Pulse conf loaded"), conf);
    char* end;
    unsigned long on = strtoul(conf, &end, 10);
    unsigned long off = strtoul(end, &end, 10);
    if (on <= PULSE_MAX_MILLIS && off <= PULSE_MAX_MILLIS) {
      _pulseOnMillis = on;
      _pulseOffMillis = off;
    }
    delete[] conf;
  } else {
    debug(F("Pulse conf not found, using defaults"));
  }
  debug(F("Pulse on/off millis"), _pulseOnMillis, _pulseOffMillis);
  if (_domoticModule.getMqttClient()->connected()) {
    publishPulseConf();
  }
}

bool savePulseConf() {
  char toSave[24] = {'\0'};
  snprintf(toSave, sizeof(toSave), "%lu %lu", _pulseOnMillis, _pulseOffMillis);
  debug(F("Saving pulse conf"), toSave);
  return _domoticModule.updateConf(PULSE_CONF_FILE, toSave);
}

// Publishes (retained) the channel timer in seconds, the same unit command/timer receives. Retained for the same reason
// as the cron fields: a subscriber that connects later or restarts gets the real value without sending a command.
void publishChannelTimer(Channel *channel) {
  _domoticModule.getMqttClient()->publish(_domoticModule.getChannelTopic(channel, "feedback/timer").c_str(),
                                          String(channel->timer / 1000).c_str(), true);
}

void publishChannelTimers() {
  for (uint8_t i = 0; i < _domoticModule.getChannelsCount(); ++i) {
    publishChannelTimer(_domoticModule.getChannel(i));
  }
}

// Publishes (retained) the current value of one cron field. Retained so any subscriber, even one that connects later or
// restarts, gets the real config immediately instead of waiting for someone to send a command.
void publishCronField(uint8_t cronNo, uint8_t fieldNo) {
  String topic = _domoticModule.getStationTopic("feedback/cron/") + String(cronNo) + "/" + String(fieldNo);
  _domoticModule.getMqttClient()->publish(topic.c_str(), _irrCronExpressions[cronNo][fieldNo], true);
}

void publishCronEnabled(uint8_t cronNo) {
  String topic = _domoticModule.getStationTopic("feedback/cron/") + String(cronNo) + "/" + CRON_ENABLE_TOPIC;
  _domoticModule.getMqttClient()->publish(topic.c_str(), _cronEnabled[cronNo] ? "1" : "0", true);
}

void publishCronState() {
  if (!_cronsLoaded) {
    return;
  }
  for (uint8_t cronNo = 0; cronNo < MAX_CRONS; ++cronNo) {
    publishCronEnabled(cronNo);
    for (uint8_t fieldNo = 0; fieldNo < CRON_FIELDS; ++fieldNo) {
      publishCronField(cronNo, fieldNo);
    }
  }
}

// Minutes and hours must be '*' or a number in range. Other fields accept names (JAN, MON...) or '?', so only length is checked.
bool isValidCronValue(uint8_t fieldNo, const char* value) {
  size_t len = strlen(value);
  if (len == 0 || len > CRON_FIELD_SIZE) {
    return false;
  }
  if (fieldNo != 1 && fieldNo != 2) {
    return true;
  }
  if (len == 1 && value[0] == '*') {
    return true;
  }
  for (size_t i = 0; i < len; ++i) {
    if (value[i] < '0' || value[i] > '9') {
      return false;
    }
  }
  int number = atoi(value);
  return number <= (fieldNo == 1 ? 59 : 23);
}

// Enables or disables a whole cron. Payload "1" / "0" (same convention as the channels enable command).
void updateCronEnableCommand(uint8_t cronNo, unsigned char* payload, unsigned int length) {
  if (length == 1 && (payload[0] == '0' || payload[0] == '1')) {
    bool enabled = payload[0] == '1';
    if (enabled != _cronEnabled[cronNo]) {
      _cronEnabled[cronNo] = enabled;
      saveCronConf(cronNo);
    }
  } else {
    debug(F("Invalid cron enable payload for cron"), cronNo);
  }
  // Always answer with the real value, so subscribers revert a rejected command
  publishCronEnabled(cronNo);
}

void updateCronCommand (char* topic, unsigned char* payload, unsigned int length) {
  // Expected topic tail: <cronNo>/<fieldNo> or <cronNo>/enable
  String prefix = _domoticModule.getStationTopic("command/cron/");
  const char* tail = topic + prefix.length();
  char* end;
  long cronID = strtol(tail, &end, 10);
  if (end == tail || *end != '/' || cronID < 0 || cronID >= MAX_CRONS) {
    debug(F("Invalid cron topic"), topic);
    return;
  }
  const char* fieldStart = end + 1;
  if (strcmp(fieldStart, CRON_ENABLE_TOPIC) == 0) {
    updateCronEnableCommand(cronID, payload, length);
    return;
  }
  long fieldID = strtol(fieldStart, &end, 10);
  if (end == fieldStart || *end != '\0' || fieldID < 0 || fieldID >= (long) CRON_FIELDS) {
    debug(F("Cron or field out of range"), topic);
    return;
  }
  char value[CRON_FIELD_STRING_SIZE] = {'\0'};
  if (length > 0 && length <= CRON_FIELD_SIZE) {
    memcpy(value, payload, length); // payload is not guaranteed to be null terminated
  }
  if (isValidCronValue(fieldID, value)) {
    updateCronField(cronID, fieldID, value);
    saveCronConf(cronID);
  } else {
    debug(F("Invalid cron value rejected for"), topic);
  }
  // Always answer with the real value: confirms an accepted change and makes subscribers revert a rejected one
  publishCronField(cronID, fieldID);
}

void loadCronConf(uint8_t cronNo) {
  debug(F("Getting configuration for cron number"), cronNo);
  char* conf = _domoticModule.getConf(CRONS_CONF_FILES[cronNo]);
  // Confs saved before the enable flag existed have no 7th token: those crons were all active, so they stay enabled
  _cronEnabled[cronNo] = true;
  if (conf) {
    debug(F("Cron conf loaded"), conf);
    size_t i = 0, chunkNo = 0, length = strlen(conf);
    while (i < length && chunkNo <= CRON_FIELDS) {
      if (conf[i] == ' ') {
        ++i;
      } else {
        char value[CRON_FIELD_STRING_SIZE] = {'\0'}; 
        int j = 0;
        while (i < length && conf[i] != ' ' && j < CRON_FIELD_SIZE) 
          value[j++] = conf[i++];
        if (chunkNo < CRON_FIELDS) {
          updateCronField(cronNo, chunkNo, value);
        } else {
          _cronEnabled[cronNo] = value[0] != '0';
        }
        ++chunkNo;
      }
    }
    delete[] conf;
  } else { 
    debug(F("Conf not found for cron number"), cronNo, F(". Setting defaults"));
    updateCronField(cronNo, 0, "0");
    updateCronField(cronNo, 1, "0");
    updateCronField(cronNo, 2, "6");
    updateCronField(cronNo, 3, "*");
    updateCronField(cronNo, 4, "*");
    updateCronField(cronNo, 5, "?");
    _cronEnabled[cronNo] = cronNo == 0; // a fresh module starts with a single active cron
  }
}

void updateCronField(uint8_t cronNo, uint8_t fieldNo, const char* value) {
  debug(F("Updating cron ["), cronNo, F("] field ["), CRON_FIELDS_NAMES[fieldNo], F("] with value:"), value);
  strncpy(_irrCronExpressions[cronNo][fieldNo], value, CRON_FIELD_SIZE);
  _irrCronExpressions[cronNo][fieldNo][CRON_FIELD_SIZE] = '\0';
}

bool saveCronConf (uint8_t cronNo) {
  // 6 cron fields + enabled flag, space separated. The 7th token is ignored by firmwares that predate the enable flag.
  char toSave[CRON_FIELDS * CRON_FIELD_SIZE + CRON_FIELDS + 2] = {'\0'}; //fields size + spaces + enabled flag + end char
  size_t cursor = 0;
  for (size_t fieldNo = 0; fieldNo < CRON_FIELDS; ++fieldNo) {
    size_t i = 0;
    while (i < CRON_FIELD_SIZE && _irrCronExpressions[cronNo][fieldNo][i] != '\0') {
      toSave[cursor++] = _irrCronExpressions[cronNo][fieldNo][i++];
    }
    toSave[cursor++]= ' ';
  }
  toSave[cursor++] = _cronEnabled[cronNo] ? '1' : '0';
  debug(F("Saving cron"), cronNo, F(" conf: "), toSave);
  return _domoticModule.updateConf(CRONS_CONF_FILES[cronNo], toSave);
}

bool changeStateCommand(char* topic, unsigned char* payload, unsigned int length) {
  if (length != 1) {
    debug(F("Invalid payload"));
  } else {
    switch (payload[0]) {
      case '0':
        if (_irrigating) {
          // Set irrigation end to 0 to simulate it should have ended 
          Channel *channel = _domoticModule.getChannel(_currChannel);
          _domoticModule.updateChannelState(channel, HIGH);
          _irrigating = false;
          debug(F("Irrigation stopped"));
        }
        return true;
      case '1':
        if (!_irrigating) {
          _irrigating = true;
          _currChannel = 0;
          debug(F("Irrigation started"));
        }
        return true;
      default:
        debug(F("Invalid state"), payload[0]);
    }
  }
  return false;
}
