#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>

#include "config.h"
#include "secrets.h"

// ===== Objects =====
LiquidCrystal_I2C lcd(LCD_ADDRESS, 20, 4);
WiFiClient espClient;
PubSubClient mqtt(espClient);
OneWire oneWire(TEMP_PIN);
DallasTemperature temperatureSensor(&oneWire);

// ===== Runtime state =====
float phValue = NAN, ecValue = NAN, tdsValue = NAN, waterTemp = NAN;
int phRaw = 0, ecRaw = 0;
bool waterLow = false, waterHigh = false, waterSafe = false;
bool phValid = false, ecValid = false, tempValid = false;
bool relayState[8] = {false};
unsigned long relayStart[8] = {0};
String operationMode = "MANUAL";
bool emergencyStop = false;

float phMin = 5.5, phMax = 6.5;
float ecMin = 900, ecMax = 1400;
float tempMin = 18, tempMax = 30;

unsigned long lastSensor = 0, lastMQTT = 0, lastLCD = 0;
unsigned long lastWiFiAttempt = 0;

enum Page { DASHBOARD, MAIN_MENU, MONITORING, PLANT, CONTROL,
            RELAY_CONTROL, AI_INSIGHTS, DEVICE_STATUS, SETTINGS };
Page currentPage = DASHBOARD;
int menuIndex = 0, selectedRelay = 0;

const char* menuItems[] = {"Monitoring", "Plant Management", "Control Mode",
                            "Relay Control", "AI Insights", "Device Status", "Settings"};
const int menuCount = 7;

String topicTelemetry = "hydro/" + String(UNIT_ID) + "/telemetry";
String topicCommand   = "hydro/" + String(UNIT_ID) + "/command";
String topicStatus    = "hydro/" + String(UNIT_ID) + "/status";
String topicEvent     = "hydro/" + String(UNIT_ID) + "/event";

// Forward declarations
void controlRelay(int channel, bool state);
void publishEvent(const char* level, const char* code, const char* message);
void allRelayOff();

// ===== LCD helpers =====
void lcdRow(uint8_t row, String message) {
  if (message.length() > 20) message.remove(20);
  while (message.length() < 20) message += ' ';
  lcd.setCursor(0, row);
  lcd.print(message);
}
String formatValue(float value, int decimal = 1) {
  return isfinite(value) ? String(value, decimal) : String("--");
}

// ===== WiFi: non-blocking reconnect =====
void wifiTask() {
  if (WiFi.status() == WL_CONNECTED) return;
  if (millis() - lastWiFiAttempt < 10000) return;
  lastWiFiAttempt = millis();
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// ===== MQTT events and commands =====
void publishEvent(const char* level, const char* code, const char* message) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["unit_id"] = UNIT_ID;
  doc["level"] = level;
  doc["code"] = code;
  doc["message"] = message;
  doc["uptime_ms"] = millis();
  String payload;
  serializeJson(doc, payload);
  mqtt.publish(topicEvent.c_str(), payload.c_str());
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, length)) return;
  const char* type = doc["type"] | "";

  if (!strcmp(type, "emergency_stop")) {
    emergencyStop = true;
    allRelayOff();
    publishEvent("CRITICAL", "ESTOP", "Emergency stop activated");
    return;
  }
  if (!strcmp(type, "clear_estop")) {
    emergencyStop = false;
    return;
  }
  if (!strcmp(type, "mode")) {
    const char* mode = doc["value"] | "MANUAL";
    if (!strcmp(mode, "AUTO") || !strcmp(mode, "MANUAL")) operationMode = mode;
    return;
  }
  if (!strcmp(type, "relay")) {
    int channel = doc["channel"] | 0;
    bool state = doc["on"] | false;
    if (channel >= 1 && channel <= 8 && !emergencyStop) {
      // Commands are manual-only; AUTO should be driven by validated control logic.
      if (operationMode == "MANUAL") controlRelay(channel, state);
    }
    return;
  }
  if (!strcmp(type, "setpoints")) {
    float newPhMin = doc["ph_min"] | phMin, newPhMax = doc["ph_max"] | phMax;
    float newEcMin = doc["ec_min"] | ecMin, newEcMax = doc["ec_max"] | ecMax;
    float newTempMin = doc["temp_min"] | tempMin, newTempMax = doc["temp_max"] | tempMax;
    if (newPhMin >= 0 && newPhMax <= 14 && newPhMin < newPhMax) { phMin = newPhMin; phMax = newPhMax; }
    if (newEcMin >= 0 && newEcMin < newEcMax) { ecMin = newEcMin; ecMax = newEcMax; }
    if (newTempMin > -40 && newTempMin < newTempMax && newTempMax < 100) { tempMin = newTempMin; tempMax = newTempMax; }
  }
}

void mqttTask() {
  if (!mqtt.connected()) {
    static unsigned long lastAttempt = 0;
    if (WiFi.status() == WL_CONNECTED && millis() - lastAttempt >= 5000) {
      lastAttempt = millis();
      String clientID = String(UNIT_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
      bool connected = (strlen(MQTT_USER) > 0)
        ? mqtt.connect(clientID.c_str(), MQTT_USER, MQTT_PASSWORD)
        : mqtt.connect(clientID.c_str());
      if (connected) {
        mqtt.subscribe(topicCommand.c_str());
        mqtt.publish(topicStatus.c_str(), "online", true);
        publishEvent("INFO", "ONLINE", "ESP32 connected");
      }
    }
  }
  if (mqtt.connected()) mqtt.loop();
}

// ===== Sensor acquisition =====
float readVoltage(int pin, int& raw) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; ++i) { sum += analogRead(pin); }
  raw = sum / 16;
  return raw * (3.3f / 4095.0f); // Confirm ADC calibration/attenuation for your ESP32 variant.
}
void readPH() {
  float voltage = readVoltage(PH_PIN, phRaw);
  phValue = 7.0f + (voltage - PH_VOLTAGE_AT_7) * (-3.0f) /
                    (PH_VOLTAGE_AT_4 - PH_VOLTAGE_AT_7);
  phValid = phRaw > 10 && phRaw < 4085 && isfinite(phValue) && phValue >= 0 && phValue <= 14;
}
void readEC() {
  float voltage = readVoltage(EC_PIN, ecRaw);
  // Placeholder polynomial: replace with the calibration equation for your EC module/probe.
  float ec = (133.42f * powf(voltage, 3)) - (255.86f * powf(voltage, 2)) + (857.39f * voltage);
  ecValue = fmaxf(0.0f, ec) * EC_CALIBRATION_FACTOR;
  tdsValue = ecValue * 0.5f; // Approximate conversion; depends on the chosen TDS scale.
  ecValid = ecRaw > 10 && ecRaw < 4085 && isfinite(ecValue);
}
void readTemperature() {
  temperatureSensor.requestTemperatures();
  float temp = temperatureSensor.getTempCByIndex(0);
  tempValid = temp != DEVICE_DISCONNECTED_C && temp > -40 && temp < 125;
  waterTemp = tempValid ? temp : NAN;
}
void readWaterLevel() {
#if WATER_ACTIVE_LOW
  waterLow = digitalRead(WATER_LOW_PIN) == LOW;
  waterHigh = digitalRead(WATER_HIGH_PIN) == LOW;
#else
  waterLow = digitalRead(WATER_LOW_PIN) == HIGH;
  waterHigh = digitalRead(WATER_HIGH_PIN) == HIGH;
#endif
  // Fail-safe policy: require the LOW-level switch to indicate water present.
  // Verify sensor wiring/logic; for a multi-level tank, derive safety from both switches.
  waterSafe = waterLow;
}
void readAllSensors() { readPH(); readEC(); readTemperature(); readWaterLevel(); }
void sensorTask() {
  if (millis() - lastSensor >= SENSOR_INTERVAL) {
    lastSensor = millis();
    readAllSensors();
  }
}

// ===== Relay safety =====
void controlRelay(int channel, bool state) {
  if (channel < 1 || channel > 8) return;
  const int idx = channel - 1;

  if (state) {
#if !ACTUATORS_ENABLED
    publishEvent("WARNING", "ACTUATOR_DISABLED", "Actuator output is disabled");
    return;
#endif
    if (emergencyStop || !waterSafe) {
      publishEvent("WARNING", "SAFETY_BLOCK", "Relay activation blocked");
      return;
    }
    // Mutual exclusion for channels 1 & 2 (assumed pH-up/pH-down mapping).
    if ((channel == 1 && relayState[1]) || (channel == 2 && relayState[0])) return;
  }

  relayState[idx] = state;
  relayStart[idx] = state ? millis() : 0;
#if RELAY_ACTIVE_LOW
  digitalWrite(RELAY_PIN[idx], state ? LOW : HIGH);
#else
  digitalWrite(RELAY_PIN[idx], state ? HIGH : LOW);
#endif
}
void allRelayOff() {
  // Directly drive OFF and synchronize state; do not depend on normal activation guards.
  for (int i = 0; i < 8; ++i) {
#if RELAY_ACTIVE_LOW
    digitalWrite(RELAY_PIN[i], HIGH);
#else
    digitalWrite(RELAY_PIN[i], LOW);
#endif
    relayState[i] = false;
    relayStart[i] = 0;
  }
}
void relaySafetyTask() {
  if (emergencyStop || !waterSafe) allRelayOff();
  for (int i = 0; i < 8; ++i) {
    if (relayState[i] && millis() - relayStart[i] >= RELAY_MAX_ON_TIME) {
      controlRelay(i + 1, false);
      publishEvent("WARNING", "RELAY_TIMEOUT", "Maximum relay time reached");
    }
  }
}

// ===== Telemetry =====
void publishTelemetry() {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["unit_id"] = UNIT_ID;
  doc["uptime_ms"] = millis();
  if (phValid) doc["ph"] = phValue; else doc["ph"] = nullptr;
  if (ecValid) doc["ec_us_cm"] = ecValue; else doc["ec_us_cm"] = nullptr;
  if (ecValid) doc["tds_ppm"] = tdsValue; else doc["tds_ppm"] = nullptr;
  if (tempValid) doc["temperature_c"] = waterTemp; else doc["temperature_c"] = nullptr;
  doc["water_low"] = waterLow;
  doc["water_high"] = waterHigh;
  doc["water_safe"] = waterSafe;
  doc["sensor_ok"]["ph"] = phValid;
  doc["sensor_ok"]["ec"] = ecValid;
  doc["sensor_ok"]["temperature"] = tempValid;
  doc["sensor_ok"]["water"] = true;
  doc["mode"] = operationMode;
  doc["emergency_stop"] = emergencyStop;
  JsonArray relays = doc["relay"].to<JsonArray>();
  for (bool state : relayState) relays.add(state);
  doc["rssi"] = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -127;
  String payload;
  serializeJson(doc, payload);
  mqtt.publish(topicTelemetry.c_str(), payload.c_str());
}
void telemetryTask() {
  if (millis() - lastMQTT >= MQTT_INTERVAL) {
    lastMQTT = millis();
    publishTelemetry();
  }
}

// ===== UI (retained from original) =====
void showDashboard() {
  lcdRow(0, String(UNIT_ID) + " HYDROPONICS");
  lcdRow(1, "pH:" + formatValue(phValue, 2) + " EC:" + formatValue(ecValue, 0));
  lcdRow(2, "Temp:" + formatValue(waterTemp) + "C Water:" + String(waterSafe ? "SAFE" : "LOW"));
  lcdRow(3, operationMode + " WiFi:" + String(WiFi.status() == WL_CONNECTED ? "ON" : "OFF"));
}
void showMonitoring() {
  lcdRow(0, "SENSOR MONITORING");
  lcdRow(1, "pH: " + formatValue(phValue, 2) + (phValid ? " OK" : " ERR"));
  lcdRow(2, "EC: " + formatValue(ecValue, 0) + " T:" + formatValue(waterTemp));
  lcdRow(3, "Water:" + String(waterSafe ? "SAFE" : "LOW"));
}
void showPlant() { lcdRow(0,"PLANT MANAGEMENT"); lcdRow(1,"Crop: Set via IoT"); lcdRow(2,"Growth: HST"); lcdRow(3,"BACK to menu"); }
void showControl() {
  lcdRow(0,"OPERATION MODE");
  lcdRow(1,operationMode=="AUTO" ? "> AUTO" : "  AUTO");
  lcdRow(2,operationMode=="MANUAL" ? "> MANUAL" : "  MANUAL");
  lcdRow(3,"SELECT: Change");
}
void showRelay() {
  lcdRow(0,"RELAY CONTROL " + String(selectedRelay+1));
  lcdRow(1,"Channel " + String(selectedRelay+1));
  lcdRow(2,relayState[selectedRelay] ? "Status: ON" : "Status: OFF");
  lcdRow(3,ACTUATORS_ENABLED ? "SEL Toggle BACK" : "ACTUATORS LOCKED");
}
void showInsights() {
  String insight="All parameters OK";
  if (!waterSafe) insight="Water level LOW";
  else if (!phValid || !ecValid || !tempValid) insight="Check sensor";
  else if (phValue<phMin) insight="pH below target";
  else if (phValue>phMax) insight="pH above target";
  else if (ecValue<ecMin || ecValue>ecMax) insight="EC outside target";
  else if (waterTemp<tempMin || waterTemp>tempMax) insight="Temperature alert";
  lcdRow(0,"SYSTEM INSIGHTS"); lcdRow(1,insight); lcdRow(2,"Rule-based analysis"); lcdRow(3,"BACK to menu");
}
void showDevice() {
  lcdRow(0,"DEVICE STATUS");
  lcdRow(1,WiFi.status()==WL_CONNECTED ? "WiFi CONNECTED" : "WiFi OFFLINE");
  lcdRow(2,mqtt.connected() ? "MQTT CONNECTED" : "MQTT OFFLINE");
  lcdRow(3,"RSSI: " + String(WiFi.status()==WL_CONNECTED ? WiFi.RSSI() : -127));
}
void showSettings() {
  lcdRow(0,"SYSTEM SETTINGS");
  lcdRow(1,"pH " + String(phMin,1) + "-" + String(phMax,1));
  lcdRow(2,"EC " + String(ecMin,0) + "-" + String(ecMax,0));
  lcdRow(3,"Setpoint via IoT");
}
void showMenu() {
  lcdRow(0,"MAIN MENU");
  int start=(menuIndex/3)*3;
  for (int i=0;i<3;i++) {
    int idx=start+i;
    if (idx<menuCount) lcdRow(i+1,String(idx==menuIndex?">":" ")+menuItems[idx]);
    else lcdRow(i+1,"");
  }
}
enum Button { NONE, UP, DOWN, SELECT, BACK };
Button readButton() {
  static const int pins[]={BTN_UP,BTN_DOWN,BTN_RIGHT,BTN_MIDDLE,BTN_BACK};
  static const Button keys[]={UP,DOWN,SELECT,SELECT,BACK};
  static unsigned long lastPress=0;
  if (millis()-lastPress<180) return NONE;
  for (int i=0;i<5;i++) if (digitalRead(pins[i])==LOW) { lastPress=millis(); return keys[i]; }
  return NONE;
}
void menuTask() {
  Button button=readButton();
  if (button==NONE) return;
  if (button==BACK) { currentPage=MAIN_MENU; return; }
  if (currentPage==DASHBOARD) { if(button==SELECT) currentPage=MAIN_MENU; return; }
  if (currentPage==MAIN_MENU) {
    if(button==UP) menuIndex=(menuIndex-1+menuCount)%menuCount;
    if(button==DOWN) menuIndex=(menuIndex+1)%menuCount;
    if(button==SELECT) {
      switch(menuIndex) {
        case 0: currentPage=MONITORING; break;
        case 1: currentPage=PLANT; break;
        case 2: currentPage=CONTROL; break;
        case 3: currentPage=RELAY_CONTROL; break;
        case 4: currentPage=AI_INSIGHTS; break;
        case 5: currentPage=DEVICE_STATUS; break;
        case 6: currentPage=SETTINGS; break;
      }
    }
    return;
  }
  if(currentPage==CONTROL) {
    if(button==SELECT) {
      operationMode=(operationMode=="MANUAL")?"AUTO":"MANUAL";
      if(operationMode=="AUTO") allRelayOff(); // AUTO logic not implemented yet: keep outputs de-energized.
    }
    return;
  }
  if(currentPage==RELAY_CONTROL) {
    if(button==UP) selectedRelay=(selectedRelay+7)%8;
    if(button==DOWN) selectedRelay=(selectedRelay+1)%8;
    if(button==SELECT && operationMode=="MANUAL" && !emergencyStop)
      controlRelay(selectedRelay+1,!relayState[selectedRelay]);
    return;
  }
  if(button==SELECT) currentPage=MAIN_MENU;
}
void displayTask() {
  if(millis()-lastLCD<300) return;
  lastLCD=millis();
  switch(currentPage) {
    case DASHBOARD: showDashboard(); break;
    case MAIN_MENU: showMenu(); break;
    case MONITORING: showMonitoring(); break;
    case PLANT: showPlant(); break;
    case CONTROL: showControl(); break;
    case RELAY_CONTROL: showRelay(); break;
    case AI_INSIGHTS: showInsights(); break;
    case DEVICE_STATUS: showDevice(); break;
    case SETTINGS: showSettings(); break;
  }
}

// ===== Arduino entry points =====
void setup() {
  Serial.begin(115200);

  // Set relay output latch to OFF before enabling output mode.
  for (int i=0;i<8;i++) {
#if RELAY_ACTIVE_LOW
    digitalWrite(RELAY_PIN[i], HIGH);
#else
    digitalWrite(RELAY_PIN[i], LOW);
#endif
    pinMode(RELAY_PIN[i], OUTPUT);
    relayState[i]=false;
  }
  pinMode(BTN_UP,INPUT_PULLUP); pinMode(BTN_DOWN,INPUT_PULLUP);
  pinMode(BTN_RIGHT,INPUT_PULLUP); pinMode(BTN_MIDDLE,INPUT_PULLUP); pinMode(BTN_BACK,INPUT_PULLUP);
  pinMode(WATER_LOW_PIN,INPUT_PULLUP); pinMode(WATER_HIGH_PIN,INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(PH_PIN,ADC_11db);
  analogSetPinAttenuation(EC_PIN,ADC_11db);

  temperatureSensor.begin();
  Wire.begin(LCD_SDA,LCD_SCL);
  lcd.init(); lcd.backlight(); lcd.clear();
  lcdRow(0,"SMART HYDROPONICS");
  lcdRow(1,"ESP32 CONTROLLER");
  lcdRow(2,UNIT_ID);
  lcdRow(3,"INITIALIZING...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
  mqtt.setServer(MQTT_HOST,MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(1024);

  readAllSensors();
  currentPage=DASHBOARD;
  Serial.println("SYSTEM READY");
}

void loop() {
  wifiTask();
  mqttTask();
  sensorTask();
  relaySafetyTask();
  telemetryTask();
  menuTask();
  displayTask();
  delay(2);
}
