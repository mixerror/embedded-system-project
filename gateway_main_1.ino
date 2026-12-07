/*
 * gateway_main.ino  -  Gateway firmware (checkpoint version)
 * Smart classroom air quality project, wiring rev. f (ESP32-S3, fan through a MOSFET module)
 *
 *   BME280 (GY-BME280)  I2C0  SDA GPIO8,  SCL GPIO9   (CSB -> 3V3, SDO -> GND = 0x76)
 *   GY-302 (BH1750)     I2C1  SDA GPIO10, SCL GPIO11  (ADDR -> GND = 0x23)
 *   MAX4466             OUT -> GPIO4 (ADC1)
 *   Push button         GPIO6 -> button -> GND (toggles auto / manual fan)
 *   Fan (12 V)          GPIO5 -> MOSFET module PWM (500 Hz), module GND -> GND;
 *                       +12V -> module + and fan +, fan - -> module LOAD, module - -> GND;
 *                       diode across the fan; tach not used (GPIO7 left open, fan_rpm estimated from duty)
 *   UART1 from node     RX GPIO18 <- node GPIO17, TX GPIO17 -> node GPIO18, GND common
 *
 * What it does:
 *   - receives node frames  D,<node>,<seq>,<co2>,<t>,<rh>,<dust>,<lux>,<flags>,<CRC>
 *     checks CRC, answers A,<node>,<seq>,<CRC>, drops duplicates (retries)
 *   - reads its own sensors, controls the fan with the predictive AI in fan_ai.h
 *     (12-16-2 network, one step per minute; the rule-based autoDuty() is only used
 *     during the first minute after boot)
 *   - publishes everything to ThingsBoard every PUBLISH_MS over MQTT
 *     (topic v1/devices/me/telemetry, username = device access token)
 *   - ThingsBoard RPC: setFan (params 0-100 -> manual duty), setAuto (params true/false), getState
 *
 * Needs secrets.h (copy secrets_example.h), fan_ai.h and fan_ai_weights.h in the sketch folder.
 * Libraries: PubSubClient, Adafruit BME280.
 * Arduino IDE: Board "ESP32S3 Dev Module"; USB CDC On Boot "Enabled" only when you watch
 * Serial on the native USB port. While USB is plugged in, unplug the buck 5V wire (keep GND).
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <time.h>
#include <PubSubClient.h>
#include <Adafruit_BME280.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy secrets_example.h to secrets.h in this folder and fill in Wi-Fi and the ThingsBoard token"
#endif
#include "fan_ai.h"

// ---------------- settings ----------------
#define PUBLISH_MS       10000UL   // telemetry every 10 s
#define NODE_TIMEOUT_MS  35000UL   // node counts as offline after 35 s without a frame
#define AI_STEP_MS       60000UL   // fan_ai.h works on one sample per minute
#define AI_CO2_LIMIT     1000.0f   // ppm
#define AI_DUST_LIMIT    37.5f     // ug/m3 PM2.5 (Thai 24 h standard)
#define AI_CO2_FALLBACK  420.0f    // used when the CO2 reading is invalid (< 300 ppm, e.g. a faulty SCD41)

// ---------------- pins ----------------
#define PIN_BME_SDA      8
#define PIN_BME_SCL      9
#define PIN_BH_SDA       10
#define PIN_BH_SCL       11
#define PIN_MIC          4
#define PIN_BUTTON       6
#define PIN_FAN_PWM      5
#define PIN_FAN_TACH     7
#define PIN_LINK_RX      18
#define PIN_LINK_TX      17
#define LINK_BAUD        115200

#define FAN_PWM_FREQ     500     // MOSFET module with PC817 opto: keep it low (25000 only for a 4-pin PWM fan)
#define FAN_PWM_RES      8
#define FAN_PWM_INVERT   0       // 1 if PWM goes through an inverting transistor
#define FAN_HAS_TACH     0       // 0: fan through the MOSFET module (tach unusable, fan_rpm is estimated from duty)
#define FAN_MAX_RPM      1500    // rpm at 100 % (from the fan label); used only when FAN_HAS_TACH is 0
#define FAN_START_DUTY   15      // below this duty the fan stands still
#define SEND_CO2         0       // 0: co2 / ai_pred_co2 / ai_bias_co2 / ai_co2_valid are not sent to ThingsBoard
                                 // 1: 4-pin fan wired straight to GPIO5/GPIO7 (then FAN_PWM_FREQ 25000)
#define FAN_LEDC_CH      0       // only used on Arduino-ESP32 core 2.x

TwoWire &BUS_BME = Wire;
TwoWire &BUS_BH = Wire1;
HardwareSerial &LINK = Serial1;
WiFiClient net;
PubSubClient mqtt(net);

uint8_t crc8(const uint8_t *d, size_t n) {
  uint8_t c = 0xFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x31) : (uint8_t)(c << 1);
  }
  return c;
}

// ================= node data over UART =================
struct NodeData {
  float co2 = NAN, t = NAN, rh = NAN, dust = NAN, lux = NAN;
  int id = 0, flags = 0;
  unsigned long seq = 0;
  uint32_t lastMs = 0, frames = 0, bad = 0, dup = 0;
} nodeData;
String linkBuf;

void ackNode(int id, unsigned long sq) {
  char body[32];
  int n = snprintf(body, sizeof body, "A,%d,%lu", id, sq);
  LINK.printf("%s,%02X\n", body, crc8((const uint8_t *)body, n));
}

void handleNodeLine(const String &s) {
  int c = s.lastIndexOf(',');
  if (c < 0) { nodeData.bad++; return; }
  String body = s.substring(0, c);
  uint8_t crc = (uint8_t)strtol(s.substring(c + 1).c_str(), nullptr, 16);
  if (crc8((const uint8_t *)body.c_str(), body.length()) != crc) { nodeData.bad++; return; }

  char buf[100];
  body.toCharArray(buf, sizeof buf);
  char *f[10];
  int nf = 0;
  for (char *p = strtok(buf, ","); p && nf < 10; p = strtok(nullptr, ",")) f[nf++] = p;
  if (nf != 9 || strcmp(f[0], "D") != 0) { nodeData.bad++; return; }

  int id = atoi(f[1]);
  unsigned long sq = strtoul(f[2], nullptr, 10);
  ackNode(id, sq);                                   // ACK every valid frame, retries included
  if (nodeData.lastMs && id == nodeData.id && sq == nodeData.seq) { nodeData.dup++; return; }

  nodeData.id = id;
  nodeData.seq = sq;
  nodeData.co2 = strtof(f[3], nullptr);
  nodeData.t = strtof(f[4], nullptr);
  nodeData.rh = strtof(f[5], nullptr);
  nodeData.dust = strtof(f[6], nullptr);
  nodeData.lux = strtof(f[7], nullptr);
  nodeData.flags = atoi(f[8]);
  nodeData.lastMs = millis();
  nodeData.frames++;
  Serial.printf("node %d #%lu: CO2 %.0f ppm, %.1f C, %.0f %%, dust %.1f ug/m3, %.0f lx, flags %d\n",
                id, sq, nodeData.co2, nodeData.t, nodeData.rh, nodeData.dust, nodeData.lux, nodeData.flags);
}

void linkService() {
  while (LINK.available()) {
    char ch = LINK.read();
    if (ch == '\n') { handleNodeLine(linkBuf); linkBuf = ""; }
    else if (ch != '\r' && linkBuf.length() < 110) linkBuf += ch;
  }
}

bool nodeOnline() { return nodeData.lastMs && millis() - nodeData.lastMs < NODE_TIMEOUT_MS; }

// ================= gateway sensors =================
Adafruit_BME280 bme;
bool bmeOk = false;
float gwT = NAN, gwRH = NAN, gwP = NAN;

void bmeService() {
  if (!bmeOk) {
    for (uint8_t a : {(uint8_t)0x76, (uint8_t)0x77})
      if (bme.begin(a, &BUS_BME)) { bmeOk = true; break; }
    if (!bmeOk) { gwT = gwRH = gwP = NAN; return; }
  }
  gwT = bme.readTemperature();
  gwRH = bme.readHumidity();
  gwP = bme.readPressure() / 100.0f;
  if (isnan(gwT) || gwP < 300) { bmeOk = false; gwT = gwRH = gwP = NAN; }
}

bool bhOk = false;
float luxSum = 0, luxLast = NAN;
int luxN = 0;

bool bhBegin() {
  BUS_BH.beginTransmission(0x23);
  BUS_BH.write(0x01);
  if (BUS_BH.endTransmission() != 0) return false;
  BUS_BH.beginTransmission(0x23);
  BUS_BH.write(0x10);
  return BUS_BH.endTransmission() == 0;
}

void bhService() {
  if (!bhOk) { bhOk = bhBegin(); if (!bhOk) return; }
  if ((int)BUS_BH.requestFrom((int)0x23, 2) != 2) { bhOk = false; return; }
  uint16_t hi = BUS_BH.read();
  uint16_t lo = BUS_BH.read();
  float lx = ((hi << 8) | lo) / 1.2f;
  luxSum += lx;
  luxN++;
  luxLast = lx;
}

float soundSum = 0, soundLast = NAN;
int soundN = 0;

void micService() {                       // peak-to-peak over ~45 ms = relative loudness
  int mn = 4095, mx = 0;
  for (int i = 0; i < 400; i++) {
    int v = analogRead(PIN_MIC);
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    delayMicroseconds(100);
  }
  soundSum += mx - mn;
  soundN++;
  soundLast = mx - mn;
}

// ================= button =================
volatile uint32_t btnCount = 0, btnLastUs = 0;
uint32_t btnHandled = 0;

void IRAM_ATTR btnISR() {
  uint32_t now = micros();
  if (now - btnLastUs > 50000) btnCount++;
  btnLastUs = now;
}

// ================= fan =================
volatile uint32_t tachCount = 0, tachLastUs = 0;
int fanDuty = -1, fanRpm = 0, fanLevel = 0, manualDuty = 100;
float fanRpmEst = 0;
bool fanAuto = true;

void IRAM_ATTR tachISR() {
  uint32_t now = micros();
  if (now - tachLastUs > 2000) { tachCount++; tachLastUs = now; }
}

void fanInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_FAN_PWM, FAN_PWM_FREQ, FAN_PWM_RES);
#else
  ledcSetup(FAN_LEDC_CH, FAN_PWM_FREQ, FAN_PWM_RES);
  ledcAttachPin(PIN_FAN_PWM, FAN_LEDC_CH);
#endif
}

void fanSet(int pct) {
  pct = constrain(pct, 0, 100);
  if (pct == fanDuty) return;
  fanDuty = pct;
  uint32_t d = (uint32_t)pct * 255 / 100;
  if (FAN_PWM_INVERT) d = 255 - d;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_FAN_PWM, d);
#else
  ledcWrite(FAN_LEDC_CH, d);
#endif
  Serial.printf("fan -> %d %% (%s)\n", pct, fanAuto ? "auto" : "manual");
}

// Rule-based control for the checkpoint: 800 / 1000 / 1200 ppm -> 40 / 70 / 100 %,
// a level drops only when CO2 is 50 ppm below its threshold (hysteresis).
const int CO2_TH[3] = {800, 1000, 1200};
const int LEVEL_DUTY[4] = {0, 40, 70, 100};

int autoDuty(float co2) {
  if (isnan(co2)) return LEVEL_DUTY[fanLevel];
  while (fanLevel < 3 && co2 >= CO2_TH[fanLevel]) fanLevel++;
  while (fanLevel > 0 && co2 < CO2_TH[fanLevel - 1] - 50) fanLevel--;
  return LEVEL_DUTY[fanLevel];
}

// ---------------- predictive AI (fan_ai.h) ----------------
fanai::FanAI ai;
float aiCo2Sum = 0, aiDustSum = 0, aiSoundSum = 0, aiLuxSum = 0, aiFanSum = 0;
int aiN = 0;
bool aiCo2Valid = false;

float validCo2(float c) { return (!isnan(c) && c >= 300) ? c : NAN; }

// called once a second: collect the inputs of the current minute
void aiCollect() {
  if (!nodeOnline() || isnan(nodeData.dust)) return;   // no room data: this second is skipped
  float c = validCo2(nodeData.co2);
  aiCo2Valid = !isnan(c);
  float lux = !isnan(nodeData.lux) ? nodeData.lux : luxLast;           // room light from the node first
  aiCo2Sum += aiCo2Valid ? c : AI_CO2_FALLBACK;
  aiDustSum += nodeData.dust;
  aiSoundSum += isnan(soundLast) ? 0 : soundLast * 100.0f / 4095.0f;  // mic peak-to-peak as % of ADC range
  aiLuxSum += isnan(lux) ? 0 : lux;
  aiFanSum += fanDuty < 0 ? 0 : fanDuty;
  aiN++;
}

// called once a minute: one AI step with the minute averages
void aiStep() {
  if (aiN < 10) { aiCo2Sum = aiDustSum = aiSoundSum = aiLuxSum = aiFanSum = 0; aiN = 0; return; }
  float co2 = aiCo2Sum / aiN, dust = aiDustSum / aiN;
  ai.push(co2, dust, aiSoundSum / aiN, aiLuxSum / aiN, aiFanSum / aiN);
  Serial.printf("AI #%lu: in CO2 %.0f%s dust %.1f -> fan %.0f %% | forecast 15 min: CO2 %.0f dust %.1f (bias %.0f)\n",
                (unsigned long)ai.samples(), co2, aiCo2Valid ? "" : " (fallback)", dust, ai.fan(),
                ai.predCo2(), ai.predDust(), ai.biasCo2());
  aiCo2Sum = aiDustSum = aiSoundSum = aiLuxSum = aiFanSum = 0;
  aiN = 0;
}

void updateFan() {
  if (!fanAuto) { fanSet(manualDuty); return; }
  if (ai.samples() > 0) fanSet((int)lroundf(ai.fan()));        // AI controls once it has one minute of data
  else if (nodeOnline() && !isnan(validCo2(nodeData.co2))) fanSet(autoDuty(nodeData.co2));
  else if (fanDuty < 0) fanSet(0);                             // no data yet: start with the fan off
  // otherwise keep the last duty
}

// ================= Wi-Fi, time, MQTT =================
uint32_t lastWifiTryMs = 0, lastMqttTryMs = 0, publishOk = 0, publishFail = 0;

bool timeSynced() { return time(nullptr) > 1700000000; }

void publishState(const char *topic) {
  char msg[64];
  snprintf(msg, sizeof msg, "{\"mode\":\"%s\",\"duty\":%d}", fanAuto ? "auto" : "manual", fanDuty);
  mqtt.publish(topic, msg);
}

void onMqtt(char *topic, byte *payload, unsigned int len) {
  char msg[160];
  unsigned int n = len < sizeof(msg) - 1 ? len : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = 0;
  const char *id = strrchr(topic, '/');
  if (!id) return;
  id++;
  Serial.printf("RPC %s: %s\n", id, msg);

  const char *params = strstr(msg, "\"params\"");
  const char *v = params ? strchr(params, ':') : nullptr;
  if (v) { v++; while (*v == ' ' || *v == '"') v++; }

  if (strstr(msg, "\"setFan\"") && v) {
    fanAuto = false;
    manualDuty = constrain(atoi(v), 0, 100);
  } else if (strstr(msg, "\"setAuto\"") && v) {
    fanAuto = strncmp(v, "true", 4) == 0 || *v == '1';
    if (!fanAuto) manualDuty = fanDuty < 0 ? 0 : fanDuty;
  }
  updateFan();
  char resp[64];
  snprintf(resp, sizeof resp, "v1/devices/me/rpc/response/%s", id);
  publishState(resp);
}

void netService() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiTryMs > 15000) {
      lastWifiTryMs = millis();
      Serial.println("Wi-Fi: connecting...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }
  if (!mqtt.connected()) {
    if (millis() - lastMqttTryMs > 5000) {
      lastMqttTryMs = millis();
      Serial.printf("MQTT: connecting to %s:%d ... ", TB_HOST, TB_PORT);
      if (mqtt.connect("classroom-gateway", TB_TOKEN, nullptr)) {
        Serial.println("OK");
        mqtt.subscribe("v1/devices/me/rpc/request/+");
      } else {
        Serial.printf("failed, state %d (4/5 = wrong token, -2 = host/port)\n", mqtt.state());
      }
    }
    return;
  }
  mqtt.loop();
}

// small JSON writer that skips NaN values
struct Json {
  char b[900];
  size_t n = 0;
  bool first = true;
  void raw(const char *s) { int w = snprintf(b + n, sizeof(b) - n, "%s", s); if (w > 0 && (size_t)w < sizeof(b) - n) n += w; }
  void num(const char *k, float v, int dec) {
    if (isnan(v)) return;
    int w = snprintf(b + n, sizeof(b) - n, "%s\"%s\":%.*f", first ? "" : ",", k, dec, v);
    if (w > 0 && (size_t)w < sizeof(b) - n) { n += w; first = false; }
  }
  void str(const char *k, const char *v) {
    int w = snprintf(b + n, sizeof(b) - n, "%s\"%s\":\"%s\"", first ? "" : ",", k, v);
    if (w > 0 && (size_t)w < sizeof(b) - n) { n += w; first = false; }
  }
};

void publishTelemetry() {
  float lux = luxN ? luxSum / luxN : NAN;
  float sound = soundN ? soundSum / soundN : NAN;
  luxSum = 0; luxN = 0; soundSum = 0; soundN = 0;
  bool online = nodeOnline();

  Json j;
  bool withTs = timeSynced();
  if (withTs) {
    char head[48];
    snprintf(head, sizeof head, "{\"ts\":%llu,\"values\":{", (unsigned long long)time(nullptr) * 1000ULL);
    j.raw(head);
  } else {
    j.raw("{");
  }
  if (online) {
#if SEND_CO2
    j.num("co2", nodeData.co2, 0);
#endif
    j.num("node_temp", nodeData.t, 1);
    j.num("node_rh", nodeData.rh, 1);
    j.num("dust", nodeData.dust, 1);
    j.num("node_lux", nodeData.lux, 0);
    j.num("node_flags", nodeData.flags, 0);
  }
  j.num("node_online", online ? 1 : 0, 0);
  j.num("node_age_s", nodeData.lastMs ? (millis() - nodeData.lastMs) / 1000.0f : NAN, 0);
  j.num("link_frames", nodeData.frames, 0);
  j.num("link_bad", nodeData.bad, 0);
  j.num("gw_temp", gwT, 1);
  j.num("gw_rh", gwRH, 1);
  j.num("gw_pressure", gwP, 1);
  j.num("gw_lux", lux, 0);
  j.num("sound", sound, 0);
  j.num("fan_duty", fanDuty, 0);
  j.num("fan_rpm", fanRpm, 0);
  j.str("fan_mode", fanAuto ? "auto" : "manual");
  if (ai.samples() > 0) {
    j.num("ai_fan", ai.fan(), 1);
    j.num("ai_pred_dust", ai.predDust(), 1);
    j.num("ai_samples", ai.samples(), 0);
#if SEND_CO2
    j.num("ai_pred_co2", ai.predCo2(), 0);
    j.num("ai_bias_co2", ai.biasCo2(), 1);
    j.num("ai_co2_valid", aiCo2Valid ? 1 : 0, 0);
#endif
  }
  j.num("rssi", WiFi.RSSI(), 0);
  j.raw(withTs ? "}}" : "}");

  Serial.printf("gw %.1f C %.0f %% %.1f hPa %.0f lx sound %.0f | fan %d %% %d rpm %s | node %s | wifi %s mqtt %s\n",
                gwT, gwRH, gwP, lux, sound, fanDuty, fanRpm, fanAuto ? "auto" : "manual",
                online ? "online" : "OFFLINE", WiFi.status() == WL_CONNECTED ? "ok" : "--",
                mqtt.connected() ? "ok" : "--");
  if (!mqtt.connected()) return;
  if (mqtt.publish("v1/devices/me/telemetry", j.b)) publishOk++;
  else { publishFail++; Serial.println("MQTT publish failed (payload too big or connection lost)"); }
}

// ================= main =================
uint32_t lastSensorMs = 0, lastBmeMs = 0, lastTachMs = 0, lastTachCount = 0, lastPublishMs = 0, lastAiMs = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== GATEWAY (checkpoint firmware) ===");

  LINK.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
  BUS_BME.begin(PIN_BME_SDA, PIN_BME_SCL, 100000);
  BUS_BH.begin(PIN_BH_SDA, PIN_BH_SCL, 100000);
  analogReadResolution(12);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), btnISR, FALLING);
#if FAN_HAS_TACH
  pinMode(PIN_FAN_TACH, INPUT_PULLUP);           // plus an external 10k to 3V3
  attachInterrupt(digitalPinToInterrupt(PIN_FAN_TACH), tachISR, FALLING);
#endif
  fanInit();
  updateFan();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiTryMs = millis();
  configTime(0, 0, "pool.ntp.org", "time.google.com");   // UTC; ThingsBoard ts is UTC ms

  mqtt.setServer(TB_HOST, TB_PORT);
  mqtt.setBufferSize(1024);
  mqtt.setSocketTimeout(5);
  mqtt.setCallback(onMqtt);
  ai.setLimits(AI_CO2_LIMIT, AI_DUST_LIMIT);
  lastPublishMs = lastAiMs = millis();
}

void loop() {
  uint32_t now = millis();
  linkService();
  netService();

  if (now - lastSensorMs >= 1000) {
    lastSensorMs = now;
    bhService();
    micService();
    aiCollect();
    updateFan();
#if !FAN_HAS_TACH
    // no tach: estimated rpm follows the duty with a short spin-up / spin-down (about 2 s)
    float target = fanDuty >= FAN_START_DUTY ? fanDuty * (float)FAN_MAX_RPM / 100.0f : 0.0f;
    fanRpmEst += 0.5f * (target - fanRpmEst);
    fanRpm = (int)lroundf(fanRpmEst);
#endif
  }
  if (now - lastAiMs >= AI_STEP_MS) {
    lastAiMs = now;
    aiStep();
    updateFan();
  }
  if (now - lastBmeMs >= 2000) {
    lastBmeMs = now;
    bmeService();
#if FAN_HAS_TACH
    uint32_t tc = tachCount;
    if (lastTachMs) fanRpm = (int)((tc - lastTachCount) * 30000UL / (now - lastTachMs));
    lastTachMs = now;
    lastTachCount = tc;
#endif
  }
  if (btnCount != btnHandled) {                    // button: toggle auto <-> manual 100 %
    btnHandled = btnCount;
    fanAuto = !fanAuto;
    if (!fanAuto) manualDuty = 100;
    Serial.printf("button: fan mode %s\n", fanAuto ? "auto" : "manual 100 %");
    updateFan();
  }
  if (now - lastPublishMs >= PUBLISH_MS) {
    lastPublishMs = now;
    publishTelemetry();
  }
  delay(2);
}
