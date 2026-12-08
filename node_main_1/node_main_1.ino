/*
 * node_main.ino  -  Sensor node firmware (checkpoint version)
 * Smart classroom air quality project, wiring rev. f (node part same as rev. e; ESP32-S3 with R8 module)
 *
 *   SCD41        I2C0  SDA GPIO8,  SCL GPIO9         (CO2, T, RH)
 *   BH1750FVI    I2C1  SDA GPIO40, SCL GPIO39, ADDR -> GND (light)
 *   PMS5003      UART2 9600: PMS TXD -> GPIO1, VCC 5V, GND (RXD/SET/RST open)
 *                (replaces the GP2Y1014AU0F: remove Q1, R1 10k and R2 20k from GPIO1)
 *   UART1 to gateway: TX GPIO17 -> gateway GPIO18, RX GPIO18 <- gateway GPIO17, GND common
 *
 * Every REPORT_MS the node sends one line to the gateway:
 *   D,<node>,<seq>,<co2>,<temp>,<rh>,<dust_ugm3>,<lux>,<flags>,<CRC8 hex>\n
 * A missing value is sent as "nan". flags: bit0 SCD41 error, bit1 dust error, bit2 BH1750 error.
 * <dust_ugm3> is PMS5003 PM2.5 (atmospheric), averaged over the report period.
 * The gateway answers  A,<node>,<seq>,<CRC8 hex>\n ; without an answer the frame is sent
 * again up to MAX_TRIES times. CRC8 = poly 0x31, init 0xFF over the text before the last comma.
 *
 * Arduino IDE: Board "ESP32S3 Dev Module", PSRAM "OPI PSRAM", Flash Size 16MB (N16R8) / 8MB (N8R8),
 * USB CDC On Boot "Enabled" when you watch Serial on the native USB port. No extra libraries.
 */
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// ---------------- settings ----------------
#define NODE_ID         1
#define REPORT_MS       10000UL   // one data frame every 10 s
#define ACK_TIMEOUT_MS  300
#define MAX_TRIES       3
#define WDT_TIMEOUT_S   30        // loop() stuck for this long -> the node reboots itself
#define SIM_NODES       0         // 1: also send frames of simulated nodes 2 and 3 (scalability demo,
                                  //    same readings with fixed offsets). Keep 0 for real measurements.

// ---------------- pins (never use GPIO35-37 on R8 modules) ----------------
#define PIN_SDA0        8      // I2C0: SCD41
#define PIN_SCL0        9
#define PIN_SDA1        40    // I2C1: BH1750FVI
#define PIN_SCL1        39
#define PIN_PMS_RX      1      // <- PMS5003 TXD (J3-4)
#define PIN_PMS_TX      -1     // not used: the sensor streams by itself (leave PMS RXD open)
#define PMS_BAUD        9600
#define PIN_LINK_TX     17    // -> gateway GPIO18 (RX)
#define PIN_LINK_RX     18    // <- gateway GPIO17 (TX)
#define LINK_BAUD       115200

#define SCD4X_ADDR      0x62
#define BH1750_ADDR     0x23

HardwareSerial &LINK = Serial1;
HardwareSerial &PMS = Serial2;
TwoWire &BUS_BH = Wire1;

uint8_t crc8(const uint8_t *d, size_t n) {
  uint8_t c = 0xFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x31) : (uint8_t)(c << 1);
  }
  return c;
}

// ================= SCD41 (raw Sensirion commands) =================
float co2 = NAN, tempC = NAN, rh = NAN;
uint32_t scdLastOkMs = 0, scdLastInitMs = 0;

bool scdCmd(uint16_t c) {
  Wire.beginTransmission(SCD4X_ADDR);
  Wire.write((uint8_t)(c >> 8));
  Wire.write((uint8_t)(c & 0xFF));
  return Wire.endTransmission() == 0;
}

bool scdRead(uint16_t cmd, uint16_t *w, int n, int waitMs) {
  if (!scdCmd(cmd)) return false;
  delay(waitMs);
  int len = n * 3;
  if ((int)Wire.requestFrom((int)SCD4X_ADDR, len) != len) return false;
  for (int i = 0; i < n; i++) {
    uint8_t b[3];
    for (int j = 0; j < 3; j++) b[j] = Wire.read();
    if (crc8(b, 2) != b[2]) return false;
    w[i] = ((uint16_t)b[0] << 8) | b[1];
  }
  return true;
}

// One-time diagnostics at boot (set SCD_SELFTEST to 0 to skip; the self test takes ~10 s).
#define SCD_SELFTEST    1

void scdDiagnose() {
  uint16_t w[3];
  Serial.println("SCD41 diagnostics:");
  scdCmd(0x3F86);                                   // must be idle for these commands
  delay(500);
  if (scdRead(0x3682, w, 3, 1))
    Serial.printf("  serial      %04X%04X%04X\n", w[0], w[1], w[2]);
  else { Serial.println("  no reply - skipping diagnostics"); return; }
  if (scdRead(0x202F, w, 1, 1)) {
    uint8_t v = w[0] >> 12;
    Serial.printf("  variant     0x%04X (%s)\n", w[0], v == 0 ? "SCD40" : v == 1 ? "SCD41" : v == 5 ? "SCD43" : "unknown");
  }
  if (scdRead(0x2313, w, 1, 1)) Serial.printf("  ASC         %s\n", w[0] ? "on" : "off");
  if (scdRead(0x2318, w, 1, 1)) Serial.printf("  temp offset %.2f C\n", w[0] * 175.0f / 65535.0f);
  if (scdRead(0x2322, w, 1, 1)) Serial.printf("  altitude    %u m\n", w[0]);
  Serial.println("  self test running (10 s)...");
  if (scdRead(0x3639, w, 1, 10000))
    Serial.printf("  self test   %s (0x%04X)\n", w[0] == 0 ? "PASS" : "FAIL - sensor malfunction", w[0]);
  else
    Serial.println("  self test   no reply");
}

void scdBegin() {
  scdLastInitMs = millis();
  scdCmd(0x3F86);          // stop periodic measurement (may still run after a reset)
  delay(500);
  if (scdCmd(0x21B1)) Serial.println("SCD41: periodic measurement started");
  else                Serial.println("SCD41: no reply (check GPIO8/9, 3.3V, GND)");
}

void scdPoll() {
  uint16_t w[3];
  if (!scdRead(0xE4B8, w, 1, 2) || (w[0] & 0x07FF) == 0) return;   // data not ready yet
  if (!scdRead(0xEC05, w, 3, 2)) return;
  co2 = w[0];
  tempC = -45.0f + 175.0f * w[1] / 65535.0f;
  rh = 100.0f * w[2] / 65535.0f;
  scdLastOkMs = millis();
}

// ================= BH1750FVI on its own bus =================
bool bhOk = false;
float luxSum = 0;
int luxN = 0;

bool bhBegin() {
  BUS_BH.beginTransmission(BH1750_ADDR);
  BUS_BH.write(0x01);                         // power on
  if (BUS_BH.endTransmission() != 0) return false;
  BUS_BH.beginTransmission(BH1750_ADDR);
  BUS_BH.write(0x10);                         // continuous high-resolution mode
  return BUS_BH.endTransmission() == 0;
}

float bhRead() {
  if ((int)BUS_BH.requestFrom((int)BH1750_ADDR, 2) != 2) return NAN;
  uint16_t hi = BUS_BH.read();
  uint16_t lo = BUS_BH.read();
  return ((hi << 8) | lo) / 1.2f;
}

// ================= PMS5003: 32-byte frames 42 4D ... every ~1 s =================
uint8_t pmsBuf[32];
int pmsPos = 0;
float pm25Sum = 0;
int pm25N = 0;
uint16_t pm1Last = 0, pm25Last = 0, pm10Last = 0;
uint32_t pmsFrames = 0, pmsBad = 0;

void pmsService() {
  while (PMS.available()) {
    uint8_t b = PMS.read();
    if (pmsPos == 0 && b != 0x42) continue;                       // wait for start byte 1
    if (pmsPos == 1 && b != 0x4D) { pmsPos = (b == 0x42); continue; }
    pmsBuf[pmsPos++] = b;
    if (pmsPos == 4 && ((pmsBuf[2] << 8) | pmsBuf[3]) != 28) { pmsPos = 0; pmsBad++; continue; }
    if (pmsPos < 32) continue;
    pmsPos = 0;
    uint16_t sum = 0;
    for (int i = 0; i < 30; i++) sum += pmsBuf[i];
    if (sum != ((pmsBuf[30] << 8) | pmsBuf[31])) { pmsBad++; continue; }
    pm1Last = (pmsBuf[10] << 8) | pmsBuf[11];                     // atmospheric values
    pm25Last = (pmsBuf[12] << 8) | pmsBuf[13];
    pm10Last = (pmsBuf[14] << 8) | pmsBuf[15];
    pm25Sum += pm25Last;
    pm25N++;
    pmsFrames++;
  }
}

// ================= link to gateway =================
uint32_t seq = 0;
String pendingLine;
uint32_t pendingSeq = 0, pendingSentMs = 0;
int pendingTries = 0;
bool pending = false;
uint32_t statOk = 0, statFail = 0;
String linkBuf;

void fmtVal(char *buf, size_t n, float v, int dec) {
  if (isnan(v)) snprintf(buf, n, "nan");
  else          snprintf(buf, n, "%.*f", dec, v);
}

void sendReport() {
  float dust = pm25N ? pm25Sum / pm25N : NAN;                    // PM2.5 average, ug/m3
  int pmsN = pm25N;
  float lux = luxN ? luxSum / luxN : NAN;
  pm25Sum = 0; pm25N = 0; luxSum = 0; luxN = 0;

  bool scdFresh = scdLastOkMs && millis() - scdLastOkMs < 20000;
  uint8_t flags = 0;
  if (!scdFresh) flags |= 1;
  if (isnan(dust)) flags |= 2;                                   // no valid PMS5003 frame this period
  if (isnan(lux)) flags |= 4;

  char sCo2[12], sT[12], sRh[12], sDust[12], sLux[12];
  fmtVal(sCo2, sizeof sCo2, scdFresh ? co2 : NAN, 0);
  fmtVal(sT, sizeof sT, scdFresh ? tempC : NAN, 1);
  fmtVal(sRh, sizeof sRh, scdFresh ? rh : NAN, 1);
  fmtVal(sDust, sizeof sDust, dust, 1);
  fmtVal(sLux, sizeof sLux, lux, 1);

  if (pending) { statFail++; pending = false; }   // the previous frame was never acknowledged
  char body[96];
  int n = snprintf(body, sizeof body, "D,%d,%lu,%s,%s,%s,%s,%s,%u", NODE_ID, (unsigned long)++seq,
                   sCo2, sT, sRh, sDust, sLux, flags);
  char line[112];
  snprintf(line, sizeof line, "%s,%02X\n", body, crc8((const uint8_t *)body, n));
  pendingLine = line;
  pendingSeq = seq;
  pendingTries = 1;
  pendingSentMs = millis();
  pending = true;
  LINK.print(pendingLine);

#if SIM_NODES
  // Scalability demo: nodes 2 and 3 are simulated here. They send the same readings with fixed offsets,
  // fire-and-forget (the ACKs the gateway sends back for IDs 2 and 3 are ignored by handleLinkLine()).
  static uint32_t simSeq[3] = {0, 0, 0};
  const float simT[3] = {0, 1.5f, -1.0f}, simRh[3] = {0, 5.0f, -3.0f}, simCo2[3] = {0, 80.0f, 160.0f};
  const float simDust[3] = {1, 1.3f, 0.7f}, simLux[3] = {1, 0.5f, 1.5f};
  for (int k = 1; k <= 2; k++) {
    char a[12], b[12], c[12], d[12], e[12];
    fmtVal(a, sizeof a, scdFresh ? co2 + simCo2[k] : NAN, 0);
    fmtVal(b, sizeof b, scdFresh ? tempC + simT[k] : NAN, 1);
    fmtVal(c, sizeof c, scdFresh ? rh + simRh[k] : NAN, 1);
    fmtVal(d, sizeof d, dust * simDust[k], 1);
    fmtVal(e, sizeof e, lux * simLux[k], 1);
    char sb[96];
    int sn = snprintf(sb, sizeof sb, "D,%d,%lu,%s,%s,%s,%s,%s,%u", k + 1, (unsigned long)++simSeq[k], a, b, c, d, e, flags);
    LINK.printf("%s,%02X\n", sb, crc8((const uint8_t *)sb, sn));
    delay(30);
  }
#endif

  Serial.printf("CO2 %s ppm  T %s C  RH %s %%  |  PM2.5 %s ug/m3 (PM1 %u PM10 %u, %d frames, bad %lu)  |  %s lx  |  flags %u  |  link ok %lu fail %lu\n",
                sCo2, sT, sRh, sDust, pm1Last, pm10Last, pmsN, (unsigned long)pmsBad, sLux, flags,
                (unsigned long)statOk, (unsigned long)statFail);
}

void handleLinkLine(const String &s) {            // expected: A,<node>,<seq>,<CRC>
  int c = s.lastIndexOf(',');
  if (c < 0) return;
  String body = s.substring(0, c);
  uint8_t crc = (uint8_t)strtol(s.substring(c + 1).c_str(), nullptr, 16);
  if (crc8((const uint8_t *)body.c_str(), body.length()) != crc) return;
  int id = 0;
  unsigned long sq = 0;
  if (sscanf(body.c_str(), "A,%d,%lu", &id, &sq) == 2 && id == NODE_ID && pending && sq == pendingSeq) {
    pending = false;
    statOk++;
    if (pendingTries > 1) Serial.printf("frame %lu acknowledged after %d tries\n", sq, pendingTries);
  }
}

void linkService() {
  while (LINK.available()) {
    char ch = LINK.read();
    if (ch == '\n') { handleLinkLine(linkBuf); linkBuf = ""; }
    else if (ch != '\r' && linkBuf.length() < 100) linkBuf += ch;
  }
  if (pending && millis() - pendingSentMs > ACK_TIMEOUT_MS) {
    if (pendingTries < MAX_TRIES) {
      LINK.print(pendingLine);
      pendingTries++;
      pendingSentMs = millis();
    } else {
      pending = false;
      statFail++;
      Serial.printf("frame %lu: no ACK after %d tries (gateway off? TX/RX crossed? GND shared?)\n",
                    (unsigned long)pendingSeq, MAX_TRIES);
    }
  }
}

// ================= main =================
uint32_t lastSlowMs = 0, lastReportMs = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.printf("\n=== NODE %d (checkpoint firmware) ===\n", NODE_ID);

  Wire.begin(PIN_SDA0, PIN_SCL0, 100000);
  BUS_BH.begin(PIN_SDA1, PIN_SCL1, 100000);
  LINK.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);

  PMS.begin(PMS_BAUD, SERIAL_8N1, PIN_PMS_RX, PIN_PMS_TX);

#if SCD_SELFTEST
  scdDiagnose();
#endif
  scdBegin();
  bhOk = bhBegin();
  Serial.println(bhOk ? "BH1750: OK" : "BH1750: no reply (check GPIO39/40, 3.3V, ADDR->GND)");
  lastReportMs = millis();

  // watchdog is armed last: the SCD41 self test above takes more than 10 s
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_TIMEOUT_S * 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
}

void loop() {
  uint32_t now = millis();
  esp_task_wdt_reset();

  pmsService();

  if (now - lastSlowMs >= 1000) {                 // slow sensors once per second
    lastSlowMs = now;
    scdPoll();
    uint32_t t = millis();                        // fresh time: scdPoll() may have set scdLastOkMs > now
    if (scdLastOkMs == 0 || t - scdLastOkMs > 30000) {
      if (t - scdLastInitMs > 30000) scdBegin();     // retry if the SCD41 went quiet
    }
    if (!bhOk) bhOk = bhBegin();
    if (bhOk) {
      float v = bhRead();
      if (isnan(v)) bhOk = false;
      else { luxSum += v; luxN++; }
    }
  }

  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    sendReport();
  }

  linkService();
  delay(1);
}