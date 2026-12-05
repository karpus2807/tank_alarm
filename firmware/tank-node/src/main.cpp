#include <Arduino.h>
#include <driver/temperature_sensor.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Update.h>
#include <ETH.h>
#include <BLEDevice.h>
#include <Preferences.h>
#include "config.h"
#include "app_config.h"
#include "ble_name.h"
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <esp_heap_caps.h>
#include <soc/gpio_reg.h>
#include "aj_sr04m.h"       // vendored lib/aj_sr04m v0.3.0 (MIT, Cyril Brunet)
#include "aj_sr04m_priv.h"  // raw RMT symbols for the diagnostic

// Firmware version, shown in /api/status ("fw") and printed at boot.
#define FW_VERSION "tank-2026.12.05-fix4-sweep"

// Ranging mode at boot (build flag TANK_RANGE_MODE):
//   0 = normal pulseIn batches (the fix2 behaviour)
//   1 = fix3 RMT diagnostic: ONE ping every 5 s, every ECHO edge captured by the
//       RMT peripheral (vendored aj_sr04m), last 24 pings at GET /api/diag
//   2 = fix4 gap sweep: pings as fast as the module allows, then fixed gaps
//       25..500 ms and an "irr80" step, looping forever; GET /api/sweep(.csv)
// Console "MODE 0" / "MODE 1" / "MODE 2" switches until the next reboot
// ("DIAG 1" = MODE 1, "DIAG 0" = MODE 0 still work).
#ifndef TANK_RANGE_MODE
#ifdef TANK_RANGE_DIAG
#define TANK_RANGE_MODE (TANK_RANGE_DIAG ? 1 : 0)
#else
#define TANK_RANGE_MODE 2
#endif
#endif

// Raw ping debug lines (every ping). Off by default. Turn on at runtime with
// the console command "DEBUG 1" (USB or UART0) and off with "DEBUG 0".
#ifndef DEBUG_RAW_DEFAULT
#define DEBUG_RAW_DEFAULT 0
#endif
static bool dbgRaw = DEBUG_RAW_DEFAULT;

// Logs go to UART0 (Serial0) as before, and also to USB CDC (Serial) so a USB
// serial monitor on the board's USB port shows them.
static void logPrintf(const char* fmt, ...) {
  char b[360];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  Serial0.print(b);
  Serial.print(b);
}
#define LOG(...) logPrintf(__VA_ARGS__)
#define LOGLN(msg) logPrintf("%s\n", (msg))

WebServer server(HTTP_PORT);
WiFiUDP UdpWifi;

static Cfg cfg;
static bool ethStarted = false;
static bool ethStatic = false;
static bool wifiUdp = false;
static bool staUp = false;
static bool otaOk = false;
static IPAddress ethIp(0, 0, 0, 0);
static uint32_t dhcpStart = 0;
static uint32_t staTry = 0;
static IPAddress alarmPeer(0, 0, 0, 0);
static uint32_t alarmSeen = 0;
static uint32_t rebootAt = 0;
static char pageErr[80];

static const int DIST_RING = 11;
static float distRing[DIST_RING];
static uint8_t distN = 0;
static uint8_t distI = 0;
static float smoothCm = NAN;
static float rawCm = NAN;
static float spreadCm = 0;
static bool readingStable = false;
static uint32_t tightSince = 0;
static uint32_t lastAccept = 0;
static float outAnchor = NAN;
static uint8_t outRun = 0;
static float riseAnchor = NAN;
static uint8_t riseRun = 0;
static float trimCm = 0;
// A near batch (more than 3 cm closer than smoothCm) is held back until a few
// agree. See serviceRange().
static const int NEAR_N = 4;
static float nearVals[NEAR_N];
static uint8_t nearRun = 0;
// No accepted sample for FAULT_MS means the reading is invalid, not "last value".
// Normal mode: 45 s (3 empty 15 s batches). Diagnostic mode: 60 s (12 pings).
static volatile uint8_t rangeMode = TANK_RANGE_MODE;
static uint32_t faultMs() { return rangeMode ? 60000u : 45000u; }
static bool sensorFault = false;
// Per-batch echo counters, for the log and /api/status (near_pct, valid_pct).
static uint16_t batchTries = 0;
static uint16_t batchNear = 0;
static uint16_t batchValid = 0;
static uint8_t lastNearPct = 0;
static uint8_t lastValidPct = 0;
static bool levelWet = false;
static float boardC = NAN;

static void sampleBoardTemp() {
  static temperature_sensor_handle_t sensor = nullptr;
  static bool broken = false;
  if (broken) return;
  if (!sensor) {
    temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&cfg, &sensor) != ESP_OK || temperature_sensor_enable(sensor) != ESP_OK) {
      broken = true;
      sensor = nullptr;
      return;
    }
  }
  float c = 0;
  if (temperature_sensor_get_celsius(sensor, &c) == ESP_OK) boardC = c;
}

static char ipBuf[16];
static char modeIpBuf[16];

static void ipToBuf(const IPAddress& ip, char* out, size_t n) {
  snprintf(out, n, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
}

static void noteLanIp(const IPAddress& now) {
  if (now == ethIp) return;
  ethIp = now;
  if (now[0]) LOG("LAN ip %s\n", now.toString().c_str());
  else LOGLN("LAN ip lost, hotspot 192.168.4.1");
}

static void chosenIps() {
  ipToBuf(TANK_AP_IP, ipBuf, sizeof(ipBuf));
  if (cfg.mode == MODE_WIFI && WiFi.status() == WL_CONNECTED && WiFi.localIP()[0]) {
    ipToBuf(WiFi.localIP(), modeIpBuf, sizeof(modeIpBuf));
  } else if (cfg.mode == MODE_LAN && ethIp[0]) {
    ipToBuf(ethIp, modeIpBuf, sizeof(modeIpBuf));
  } else {
    strncpy(modeIpBuf, ipBuf, sizeof(modeIpBuf) - 1);
    modeIpBuf[sizeof(modeIpBuf) - 1] = 0;
  }
}

static const char* bleIp() {
  chosenIps();
  return modeIpBuf[0] ? modeIpBuf : ipBuf;
}

static bool staBegun = false;

static void startRadio() {
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);
  WiFi.setHostname("tank");
  WiFi.softAPConfig(TANK_AP_IP, TANK_AP_IP, AP_MASK);
  ipToBuf(TANK_AP_IP, ipBuf, sizeof(ipBuf));
  if (!WiFi.softAP(TANK_SSID, LINK_PASS, 6)) LOGLN("AP failed");
  if (!wifiUdp) {
    UdpWifi.begin(GROUP_PORT);
    wifiUdp = true;
  }
  staTry = millis();
  LOG("hotspot %s %s setup only\n", TANK_SSID, ipBuf);
}

static void keepHotspot() {
  static uint32_t checked = 0;
  const uint32_t now = millis();
  if (now - checked < 3000) return;
  checked = now;
  if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) return;
  const bool apUp = (WiFi.getMode() & WIFI_MODE_AP) && WiFi.softAPIP() == TANK_AP_IP;
  if (apUp) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);
  WiFi.softAPConfig(TANK_AP_IP, TANK_AP_IP, AP_MASK);
  if (WiFi.softAP(TANK_SSID, LINK_PASS, 6)) LOGLN("hotspot restored 192.168.4.1");
  else LOGLN("AP failed");
}

static IPAddress staIp(0, 0, 0, 0);

static void serviceSta() {
  if (cfg.mode != MODE_WIFI || !cfg.ssid[0]) return;
  if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) return;
  if (WiFi.status() == WL_CONNECTED && WiFi.localIP()[0]) {
    const IPAddress now = WiFi.localIP();
    const bool changed = now != staIp;
    if (!staUp || changed) LOG("home ip %s\n", now.toString().c_str());
    staIp = now;
    staUp = true;
    return;
  }
  if (staUp || staIp[0]) {
    staUp = false;
    staIp = IPAddress((uint32_t)0);
  }
  if (WiFi.status() == WL_IDLE_STATUS) return;
  const uint32_t wait = staBegun ? 45000 : 5000;
  if (millis() - staTry < wait) return;
  staTry = millis();
  staBegun = true;
  WiFi.setAutoReconnect(false);
  WiFi.begin(cfg.ssid, cfg.pass);
  LOG("wifi -> %s\n", cfg.ssid);
}

static void serviceEth() {
  if (cfg.mode != MODE_LAN) return;
  if (!ethStarted) {
    if (millis() < 1500) return;
    ETH.setPollPeriod(10);
    if (!ETH.begin(ETH_PHY_W5500, 1, PIN_ETH_CS, -1, PIN_ETH_RST, SPI2_HOST, PIN_ETH_SCK, PIN_ETH_MISO, PIN_ETH_MOSI, 20)) {
      LOGLN("LAN hardware failed");
      return;
    }
    ethStarted = true;
    dhcpStart = millis();
    LOGLN("LAN DHCP");
  }
  if (!ETH.linkUp()) {
    if (ethStatic) {
      ETH.config(IPAddress((uint32_t)0), IPAddress((uint32_t)0), IPAddress((uint32_t)0));
      ethStatic = false;
    }
    noteLanIp(IPAddress((uint32_t)0));
    dhcpStart = millis();
    return;
  }
  IPAddress now = ETH.localIP();
  if (!now[0] && !ethStatic && millis() - dhcpStart >= 30000) {
    if (ETH.config(FALLBACK_TANK_IP, FALLBACK_GATEWAY, FALLBACK_SUBNET, FALLBACK_DNS)) {
      ethStatic = true;
      now = ETH.localIP();
      LOGLN("LAN static 192.168.50.50");
    }
  }
  if (!now[0]) {
    noteLanIp(IPAddress((uint32_t)0));
    return;
  }
  noteLanIp(now);
}

static float distanceToPercent(float cm) {
  if (isnan(cm) || !(cfg.emptyCm > cfg.fullCm)) return NAN;
  float pct = (cfg.emptyCm - cm) / (cfg.emptyCm - cfg.fullCm) * 100.0f;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

static void loadTrim() {
  Preferences prefs;
  if (!prefs.begin("cfg", true)) return;
  trimCm = prefs.getFloat("trim", 0);
  prefs.end();
  if (trimCm > 25.0f) trimCm = 25.0f;
  if (trimCm < -25.0f) trimCm = -25.0f;
}

static void saveTrim() {
  Preferences prefs;
  if (!prefs.begin("cfg", false)) return;
  prefs.putFloat("trim", trimCm);
  prefs.end();
}

static float reportedPercent() {
  if (levelWet) return 100.0f;
  return distanceToPercent(smoothCm);
}

static bool reportedOk() {
  if (levelWet) return true;
  return readingStable && !isnan(smoothCm);
}

// ---- fix3 RMT diagnostic state (see serviceDiag) ----
static const uint32_t DIAG_GAP_MS = 5000;  // one trigger every 5 s
static const int DIAG_RING = 24;           // last 24 pings kept for /api/diag
static const int DIAG_RUNS = 24;           // level runs kept per ping
static const int DIAG_ISR_MAX = 12;        // GPIO-interrupt edges kept per ping
static const int DIAG_MED_N = 5;           // reported value: median of 5 valid
static const int32_t DIAG_NONE = INT32_MIN;
struct DiagPing {
  uint32_t seq;
  uint32_t t;            // millis() at the trigger
  uint8_t pre;           // ECHO level just before the trigger
  uint8_t src;           // 0 = RMT (aj_sr04m), 1 = pulseIn fallback
  int8_t lib;            // aj_sr04m status: 0 ok, 1 no echo, 2 bad crc, 3 bad frame, -1 n/a, -2 trigger error
  uint8_t trunc;         // RMT buffer full (capture cut short)
  int16_t libMm;         // aj_sr04m distance in mm, -1 when not OK
  uint16_t us;           // first HIGH width in us, 0 = none
  uint8_t pulses;        // HIGH runs seen in the capture
  uint8_t nRuns;
  uint16_t runs[DIAG_RUNS];  // bit 15 = level, bits 0-14 = duration us
  int32_t riseUs;        // ECHO rise after TRIG fell (GPIO interrupt), DIAG_NONE if none
  int32_t fallUs;        // ECHO fall after TRIG fell
  uint8_t isrEdges;      // edges seen by the interrupt
  uint8_t nIsr;
  int32_t isrT[DIAG_ISR_MAX];  // edge time after TRIG fell, us
  uint8_t isrL[DIAG_ISR_MAX];  // level after the edge
  uint16_t trigCallUs;   // time spent arming RMT + 20 us trigger
  char use;              // 'v' valid sample, 'n' near-gated, 'w' outside tank window, '-' no usable pulse
};
static DiagPing diagRing[DIAG_RING];
static uint8_t diagN = 0;
static uint8_t diagI = 0;
static uint32_t diagSeq = 0;
static float diagValid[DIAG_MED_N];
static uint8_t diagValidN = 0;
static uint8_t diagValidI = 0;
static aj_sr04m_handle_t sr04 = nullptr;
static const DiagPing* diagLast() {
  if (!diagN) return nullptr;
  return &diagRing[(diagI + DIAG_RING - 1) % DIAG_RING];
}
static void appendI32(String& s, int32_t v) {
  if (v == DIAG_NONE) s += "null";
  else s += String((long)v);
}

// ---- fix4 gap sweep state (see sweepTask) ----
// Pings run in a FreeRTOS task (core 1, above loop()), so WiFi, HTTP and OTA keep
// running. Steps loop forever: ASAP ("min": next trigger as soon as the previous
// echo is over), then fixed trigger-to-trigger gaps, then "irr80": 80 ms gaps with
// a board-temperature read plus a short pause every 2 s, like the old firmware.
#ifndef SWEEP_PINGS_PER_STEP
#define SWEEP_PINGS_PER_STEP 100
#endif
#ifndef SWEEP_IDLE_MS            // capture is over this long after the last edge
#define SWEEP_IDLE_MS 4
#endif
#ifndef SWEEP_MAX_WIN_MS         // ASAP step: give up waiting for an echo after this
#define SWEEP_MAX_WIN_MS 30
#endif
#ifndef SWEEP_GUARD_US           // ASAP step: pause between "echo over" and next trigger
#define SWEEP_GUARD_US 500
#endif
#ifndef SWEEP_IRR_GAP_MS
#define SWEEP_IRR_GAP_MS 80
#endif
#ifndef SWEEP_IRR_PINGS
#define SWEEP_IRR_PINGS 250
#endif
#ifndef SWEEP_IRR_EVERY_MS
#define SWEEP_IRR_EVERY_MS 2000
#endif
#ifndef SWEEP_IRR_EXTRA_MS       // extra pause after the temperature read in irr80
#define SWEEP_IRR_EXTRA_MS 5
#endif
#ifndef SWEEP_DISPLAY_MIN_GAP_MS // only pings from steps with at least this gap feed the display
#define SWEEP_DISPLAY_MIN_GAP_MS 100
#endif
#ifndef SWEEP_REC_INTERNAL       // ring size in internal RAM (shrunk if the heap is short)
#define SWEEP_REC_INTERNAL 2000
#endif
#ifndef SWEEP_REC_PSRAM          // ring size when the board has PSRAM
#define SWEEP_REC_PSRAM 40000
#endif
struct SweepStep {
  uint16_t gapMs;   // 0 = ASAP
  uint16_t pings;
  uint8_t irregular;
  const char* name;
};
static const SweepStep SWEEP_STEPS[] = {
    {0, SWEEP_PINGS_PER_STEP, 0, "min"},    {25, SWEEP_PINGS_PER_STEP, 0, "25"},
    {30, SWEEP_PINGS_PER_STEP, 0, "30"},    {40, SWEEP_PINGS_PER_STEP, 0, "40"},
    {50, SWEEP_PINGS_PER_STEP, 0, "50"},    {60, SWEEP_PINGS_PER_STEP, 0, "60"},
    {80, SWEEP_PINGS_PER_STEP, 0, "80"},    {100, SWEEP_PINGS_PER_STEP, 0, "100"},
    {150, SWEEP_PINGS_PER_STEP, 0, "150"},  {200, SWEEP_PINGS_PER_STEP, 0, "200"},
    {500, SWEEP_PINGS_PER_STEP, 0, "500"},  {SWEEP_IRR_GAP_MS, SWEEP_IRR_PINGS, 1, "irr80"},
};
static const int SWEEP_NSTEPS = sizeof(SWEEP_STEPS) / sizeof(SWEEP_STEPS[0]);
static volatile uint8_t sweepStepIdx = 0;
static volatile uint32_t sweepSeq = 0;
static volatile uint32_t sweepCycle = 0;
static volatile bool sweepPause = false;  // set while an OTA upload runs

static String statusJson() {
  chosenIps();
  const float cm = smoothCm;
  const float pct = reportedPercent();
  String s = "{\"role\":\"tank\",\"mode\":\"";
  s += modeName(cfg.mode);
  s += "\",\"ap\":\"";
  s += ipBuf;
  s += "\",\"ip\":\"";
  s += modeIpBuf;
  s += "\",\"cm\":";
  s += isnan(cm) ? "-1" : String(cm, 1);
  s += ",\"raw\":";
  s += isnan(rawCm) ? "-1" : String(rawCm, 1);
  s += ",\"pct\":";
  s += isnan(pct) ? "-1" : String(pct, 1);
  s += ",\"stable\":";
  s += readingStable ? "1" : "0";
  s += ",\"spread\":";
  s += String(spreadCm, 1);
  s += ",\"share\":0";
  s += ",\"fault\":";
  s += sensorFault ? "1" : "0";
  s += ",\"fw\":\"" FW_VERSION "\"";
  s += ",\"near_pct\":";
  s += String((unsigned)lastNearPct);
  s += ",\"valid_pct\":";
  s += String((unsigned)lastValidPct);
  if (rangeMode == 2) {
    // Optional, new in fix4: where the sweep is. Full data: GET /api/sweep(.csv).
    s += ",\"sweep\":{\"step\":\"";
    s += SWEEP_STEPS[sweepStepIdx].name;
    s += "\",\"target_ms\":" + String((unsigned)SWEEP_STEPS[sweepStepIdx].gapMs);
    s += ",\"cycle\":" + String((unsigned long)sweepCycle);
    s += ",\"n\":" + String((unsigned long)sweepSeq);
    s += "}";
  }
  if (rangeMode == 1) {
    // Optional, new in fix3: last diagnostic ping. Full list: GET /api/diag.
    const DiagPing* d = diagLast();
    s += ",\"diag\":{\"mode\":\"";
    s += sr04 ? "rmt" : "pulsein";
    s += "\"";
    if (d) {
      s += ",\"n\":" + String((unsigned long)d->seq);
      s += ",\"age_ms\":" + String((unsigned long)(millis() - d->t));
      s += ",\"us\":" + String((unsigned)d->us);
      s += ",\"cm\":";
      s += d->us ? String(d->us / 58.2f, 1) : "-1";
      s += ",\"pulses\":" + String((unsigned)d->pulses);
      s += ",\"rise_us\":";
      appendI32(s, d->riseUs);
    }
    s += "}";
  }
  s += ",\"lvl\":";
  s += levelWet ? "1" : "0";
  s += ",\"link\":";
  s += (alarmSeen && millis() - alarmSeen < 20000) ? "1" : "0";
  s += ",\"temp\":";
  s += isnan(boardC) ? "-1" : String(boardC, 1);
  s += ",\"empty\":";
  s += String(cfg.emptyCm, 1);
  s += ",\"full\":";
  s += String(cfg.fullCm, 1);
  s += "}";
  return s;
}

static void armReboot() {
  rebootAt = millis() + 700;
  if (rebootAt == 0) rebootAt = 1;
}

static void sortFloats(float* a, int n) {
  for (int i = 1; i < n; i++) {
    float v = a[i];
    int j = i;
    while (j > 0 && a[j - 1] > v) {
      a[j] = a[j - 1];
      j--;
    }
    a[j] = v;
  }
}

static float quantile(const float* sorted, int n, float q) {
  if (n <= 1) return sorted[0];
  float pos = q * (float)(n - 1);
  int i = (int)pos;
  float frac = pos - (float)i;
  if (i >= n - 1) return sorted[n - 1];
  return sorted[i] * (1.0f - frac) + sorted[i + 1] * frac;
}

static void copyRing(float* dst) {
  for (uint8_t i = 0; i < distN; i++) {
    int idx = (int)distI - (int)distN + (int)i;
    if (idx < 0) idx += DIST_RING;
    dst[i] = distRing[idx];
  }
}

static bool ringStats(float* median, float* spread) {
  if (distN < 5) return false;
  float tmp[DIST_RING];
  copyRing(tmp);
  sortFloats(tmp, distN);
  *median = quantile(tmp, distN, 0.5f);
  *spread = quantile(tmp, distN, 0.75f) - quantile(tmp, distN, 0.25f);
  return true;
}

static bool captureLevel(float* measured, char* err, size_t errN);

static bool calibrateFrom(float emptyCm, float fullCm, float nowPct, char* err, size_t errN) {
  if (!(emptyCm > fullCm + 2.0f) || emptyCm > 600 || fullCm < 2) {
    snprintf(err, errN, "Empty distance must be above the full distance");
    return false;
  }
  if (nowPct < 0 || nowPct > 100) {
    snprintf(err, errN, "Current water level must be 0 to 100");
    return false;
  }
  float measured = 0;
  sweepPause = true;  // fix4: the sweep task must not ping during calibration
  vTaskDelay(pdMS_TO_TICKS(60));
  const bool got = captureLevel(&measured, err, errN);
  sweepPause = false;
  if (!got) return false;
  const float span = emptyCm - fullCm;
  const float expected = emptyCm - (nowPct / 100.0f) * span;
  const float offset = measured - expected;
  if (fabsf(offset) > 25.0f) {
    snprintf(err, errN, "Reading %.1f cm is too far from %d%%", measured, (int)(nowPct + 0.5f));
    return false;
  }
  const float newEmpty = emptyCm + offset;
  const float newFull = fullCm + offset;
  if (!(newEmpty > newFull + 2.0f) || newEmpty > 600 || newFull < 2) {
    snprintf(err, errN, "Calibration is outside the sensor range");
    return false;
  }
  cfg.emptyCm = newEmpty;
  cfg.fullCm = newFull;
  trimCm = 0;
  saveCfg(cfg);
  saveTrim();
  distN = 0;
  distI = 0;
  smoothCm = measured;
  spreadCm = 0;
  readingStable = true;
  tightSince = millis();
  lastAccept = tightSince;
  outRun = 0;
  outAnchor = NAN;
  riseRun = 0;
  riseAnchor = NAN;
  nearRun = 0;
  sensorFault = false;
  snprintf(err, errN, "Echo %.1f cm is %d%%. Span stays %.1f cm", measured, (int)(nowPct + 0.5f), span);
  return true;
}

static bool runCalibrate(Field* fields, int n, char* msg, size_t msgN) {
  const char* e = fieldGet(fields, n, "cempty");
  const char* f = fieldGet(fields, n, "cfull");
  const char* p = fieldGet(fields, n, "cnow");
  if (!e || !e[0] || !f || !f[0] || !p || !p[0]) {
    snprintf(msg, msgN, "Enter empty, full, and the current water level");
    return false;
  }
  return calibrateFrom(atof(e), atof(f), atof(p), msg, msgN);
}

static void handleSave() {
  Field fields[40];
  memset(fields, 0, sizeof(fields));
  int n = 0;
  int args = server.args();
  for (int i = 0; i < args && n < 40; i++) {
    strncpy(fields[n].key, server.argName(i).c_str(), sizeof(fields[n].key) - 1);
    strncpy(fields[n].val, server.arg(i).c_str(), sizeof(fields[n].val) - 1);
    n++;
  }
  char err[80];
  const float oldEmpty = cfg.emptyCm;
  const float oldFull = cfg.fullCm;
  if (!applyFields(cfg, true, fields, n, err, sizeof(err))) {
    strncpy(pageErr, err, sizeof(pageErr) - 1);
    pageErr[sizeof(pageErr) - 1] = 0;
    chosenIps();
    server.send(400, "text/html", portalPage(true, cfg, ipBuf, modeIpBuf, pageErr));
    return;
  }
  saveCfg(cfg);
  if (fabsf(cfg.emptyCm - oldEmpty) > 0.05f || fabsf(cfg.fullCm - oldFull) > 0.05f) {
    trimCm = 0;
    saveTrim();
  }
  server.send(200, "text/html", "<p>Saved. Rebooting into the selected mode.</p>");
  armReboot();
}

static void handleCalibrate() {
  Field fields[8];
  memset(fields, 0, sizeof(fields));
  int n = 0;
  for (int i = 0; i < server.args() && n < 8; i++) {
    strncpy(fields[n].key, server.argName(i).c_str(), sizeof(fields[n].key) - 1);
    strncpy(fields[n].val, server.arg(i).c_str(), sizeof(fields[n].val) - 1);
    n++;
  }
  char msg[80];
  const bool ok = runCalibrate(fields, n, msg, sizeof(msg));
  chosenIps();
  server.send(ok ? 200 : 400, "text/html", portalPage(true, cfg, ipBuf, modeIpBuf, msg));
}

static void handleReset() {
  clearCfg();
  server.send(200, "text/html", "<p>Reset. Rebooting to the hotspot.</p>");
  armReboot();
}

static void handleUpdateFinish() {
  if (!otaOk || Update.hasError()) {
    Update.abort();
    otaOk = false;
    server.send(500, "text/plain", Update.errorString());
    return;
  }
  server.send(200, "text/plain", "ok");
  armReboot();
}

static void handleUpdateUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaOk = false;
    sweepPause = true;  // fix4: no pinging while the new image is written
    LOG("update %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      LOG("update begin %s\n", Update.errorString());
      sweepPause = false;
      return;
    }
    otaOk = true;
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!otaOk) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      otaOk = false;
      Update.abort();
      sweepPause = false;
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (!otaOk) return;
    otaOk = Update.end(true);
    if (!otaOk) sweepPause = false;
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    otaOk = false;
    sweepPause = false;
  }
}

static String wifiListJson(bool start) {
  int n = WiFi.scanComplete();
  if (start && n != WIFI_SCAN_RUNNING) {
    WiFi.scanDelete();
    WiFi.scanNetworks(true, true);
    n = WIFI_SCAN_RUNNING;
  }
  if (n < 0) {
    if (n != WIFI_SCAN_RUNNING) WiFi.scanNetworks(true, true);
    return "{\"scanning\":1,\"networks\":[]}";
  }
  struct Item {
    char ssid[33];
    int rssi;
  } items[16];
  int count = 0;
  for (int i = 0; i < n && count < 16; i++) {
    String ssid = WiFi.SSID(i);
    if (!ssid.length() || ssid.length() > 32) continue;
    bool printable = true;
    for (unsigned j = 0; j < ssid.length(); j++) {
      if ((unsigned char)ssid[j] < 32) printable = false;
    }
    if (!printable) continue;
    int found = -1;
    for (int j = 0; j < count; j++) {
      if (!strcmp(items[j].ssid, ssid.c_str())) found = j;
    }
    const int rssi = WiFi.RSSI(i);
    if (found >= 0) {
      if (rssi > items[found].rssi) items[found].rssi = rssi;
      continue;
    }
    strncpy(items[count].ssid, ssid.c_str(), 32);
    items[count].ssid[32] = 0;
    items[count].rssi = rssi;
    count++;
  }
  for (int i = 0; i < count; i++) {
    for (int j = i + 1; j < count; j++) {
      if (items[j].rssi > items[i].rssi) {
        Item tmp = items[i];
        items[i] = items[j];
        items[j] = tmp;
      }
    }
  }
  String s = "{\"scanning\":0,\"networks\":[";
  for (int i = 0; i < count; i++) {
    if (i) s += ',';
    s += "{\"ssid\":\"";
    for (const char* p = items[i].ssid; *p; p++) {
      if (*p == '"' || *p == '\\') s += '\\';
      s += *p;
    }
    s += "\",\"rssi\":";
    s += items[i].rssi;
    s += '}';
  }
  s += "]}";
  WiFi.scanDelete();
  return s;
}

static String diagJson();
static String sweepJson();
static void handleSweepCsv();

static void startHttp() {
  server.on("/", HTTP_GET, []() {
    pageErr[0] = 0;
    chosenIps();
    server.send(200, "text/html", portalPage(true, cfg, ipBuf, modeIpBuf, ""));
  });
  server.on("/api/status", HTTP_GET, []() {
    server.send(200, "application/json", statusJson());
  });
  server.on("/api/diag", HTTP_GET, []() {  // fix3: read-only per-ping RMT data
    server.send(200, "application/json", diagJson());
  });
  server.on("/api/sweep", HTTP_GET, []() {  // fix4: read-only sweep summary
    server.send(200, "application/json", sweepJson());
  });
  server.on("/api/sweep.csv", HTTP_GET, handleSweepCsv);  // fix4: read-only per-ping CSV
  server.on("/api/wifi", HTTP_GET, []() {
    server.send(200, "application/json", wifiListJson(server.hasArg("start")));
  });
  server.on("/save", HTTP_POST, handleSave);
  server.on("/calibrate", HTTP_POST, handleCalibrate);
  server.on("/reset", HTTP_POST, handleReset);
  server.on("/update", HTTP_POST, handleUpdateFinish, handleUpdateUpload);
  server.enableCORS(true);
  server.begin();
}

static void takeAlarm(const char* buf, IPAddress from) {
  if (!(jsonFromAlarm(buf) && strstr(buf, "\"role\":\"alarm\""))) return;
  alarmPeer = from;
  alarmSeen = millis();
}

static void pollUdp() {
  if (!wifiUdp) return;
  int ps = UdpWifi.parsePacket();
  while (ps > 0) {
    char buf[160];
    int n = UdpWifi.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = 0;
      takeAlarm(buf, UdpWifi.remoteIP());
    }
    ps = UdpWifi.parsePacket();
  }
}

static bool sendUdp(IPAddress dest, const char* buf) {
  if (!wifiUdp || !UdpWifi.beginPacket(dest, GROUP_PORT)) return false;
  UdpWifi.write(reinterpret_cast<const uint8_t*>(buf), strlen(buf));
  return UdpWifi.endPacket() == 1;
}

static IPAddress bcastOf(IPAddress ip, IPAddress sn) {
  IPAddress b;
  for (int i = 0; i < 4; i++) b[i] = (ip[i] & sn[i]) | (uint8_t)(~sn[i]);
  return b;
}

static void sendStatus(float cm, float pct, bool ok) {
  if (cfg.mode == MODE_NONE) return;
  char lan[13], wifi[13];
  macToHex(TANK_MAC, lan);
  macToHex(TANK_WIFI_MAC, wifi);
  char buf[TANK_PACKET_MAX];
  int used = snprintf(buf, sizeof(buf),
                      "{\"mac\":\"%s\",\"lan\":\"%s\",\"wifi\":\"%s\",\"role\":\"tank\",\"id\":%u,\"cm\":%.1f,\"pct\":%.1f,\"ok\":%u,\"lvl\":%u,"
                      "\"lo\":%u,\"md\":%u,\"hi\":%u,\"cr\":%u,\"rb\":%u,\"ls\":%u,\"fault\":%u,",
                      lan, lan, wifi, TANK_ID, isnan(cm) ? -1.0f : cm, isnan(pct) ? -1.0f : pct, ok ? 1u : 0u,
                      levelWet ? 1u : 0u, cfg.lowPct, cfg.midPct, cfg.highPct, cfg.critPct, cfg.resetPct, cfg.levelSolid,
                      sensorFault ? 1u : 0u);
  const BeepPat* pats[] = {&cfg.low, &cfg.mid, &cfg.high, &cfg.crit};
  const char* keys[] = {"lp", "mp", "hp", "cp"};
  for (int i = 0; i < 4 && used > 0 && used < (int)sizeof(buf) - 40; i++) {
    used += snprintf(buf + used, sizeof(buf) - used, "\"%s\":[%u,%u,%u,%u,%u]%s", keys[i], pats[i]->count,
                     pats[i]->onMs, pats[i]->innerMs, pats[i]->groupMs, pats[i]->times, i == 3 ? "}" : ",");
  }
  if (used > 0 && used < (int)sizeof(buf) && buf[used - 1] != '}') {
    if (used < (int)sizeof(buf) - 1) {
      buf[used++] = '}';
      buf[used] = 0;
    }
  }
  if (cfg.mode == MODE_AP && wifiUdp) {
    sendUdp(bcastOf(TANK_AP_IP, AP_MASK), buf);
    sendUdp(IPAddress(255, 255, 255, 255), buf);
    if (alarmSeen && alarmPeer[0]) sendUdp(alarmPeer, buf);
  } else if (cfg.mode == MODE_WIFI && wifiUdp && staUp) {
    sendUdp(bcastOf(WiFi.localIP(), WiFi.subnetMask()), buf);
    sendUdp(IPAddress(255, 255, 255, 255), buf);
    if (alarmSeen && alarmPeer[0]) sendUdp(alarmPeer, buf);
  } else if (cfg.mode == MODE_LAN && wifiUdp && ethIp[0]) {
    sendUdp(ETH.broadcastIP(), buf);
    sendUdp(IPAddress(255, 255, 255, 255), buf);
    if (alarmSeen && alarmPeer[0]) sendUdp(alarmPeer, buf);
  }
}

// 58.2 us per cm is the round trip near 20 C.
// When an air-temperature sensor is added, only this function should change.
static float echoUsToCm(unsigned long us) {
  if (us < 200 || us > 30000) return NAN;
  return (float)us / 58.2f;
}

// Near-echo plausibility gate.
// The JSN-SR04T has one transducer and its blind zone is about 25 cm (datasheet).
// On this tank it reports a tight false echo at 20.0-23.8 cm (mean 22.5) on 88-98%
// of pings, while the water is lower. The level sensor sits at the full mark
// (about 20 cm under the lid), so while it reads DRY the water cannot be that
// close. Echoes nearer than max(full + 5 cm, 25 cm) are then rejected. 25 cm sits
// above the whole false cluster (max 23.8 cm seen) and matches the datasheet blind
// zone. This only READS levelWet; the level sensor code is unchanged.
static const float NEAR_GATE_MARGIN_CM = 5.0f;
static const float BLIND_ZONE_CM = 25.0f;
static float nearGateCm() {
  float g = cfg.fullCm + NEAR_GATE_MARGIN_CM;
  if (g < BLIND_ZONE_CM) g = BLIND_ZONE_CM;
  return g;
}

static bool echoNear(float d) {
  return !isnan(d) && !levelWet && d < nearGateCm();
}

// Closer than 20 cm is treated as the probe ringing, not water.
static bool echoOk(float d, bool calibrate) {
  if (!(d >= 20.0f && d <= 450.0f)) return false;
  if (echoNear(d)) return false;
  if (calibrate || !(cfg.emptyCm > cfg.fullCm + 2.0f)) return true;
  float hi = cfg.emptyCm + 40.0f;
  if (hi > 450.0f) hi = 450.0f;
  float lo = cfg.fullCm - 5.0f;
  if (lo < 20.0f) lo = 20.0f;
  return d >= lo && d <= hi;
}

static float pingCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(20);
  digitalWrite(PIN_TRIG, LOW);
  const unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000UL);
  const float cm = echoUsToCm(us);
  if (dbgRaw) LOG("PING us=%lu cm=%.1f\n", us, isnan(cm) ? -1.0f : cm);
  if (isnan(cm)) {
    rawCm = NAN;
    return NAN;
  }
  rawCm = cm;
  if (us < 1164 || us > 24000) return NAN;
  return rawCm;
}

// ---------------------------------------------------------------------------
// fix3 RMT diagnostic (TANK_RANGE_DIAG / console "DIAG 1").
// Every DIAG_GAP_MS: exactly one 20 us trigger. aj_sr04m arms an RMT RX channel
// on ECHO (1 us ticks, glitches < 1 us filtered); the capture ends when one
// level lasts 30 ms, so every HIGH/LOW run within ~30 ms of the last edge is
// recorded. A GPIO interrupt on the same pin timestamps each edge with
// esp_timer, which gives trigger->rise time (RMT gives run lengths only).
// cm = first HIGH width / 58.2. Each ping is one sample; the reported distance
// is the median of the last 5 valid samples; no valid sample for 60 s = fault.
// The ping blocks loop() ~31 ms (up to 100 ms when no echo) once per 5 s.
static volatile bool isrArmed = false;
static volatile uint8_t isrN = 0;
static volatile uint8_t isrCount = 0;
static volatile int64_t isrT[DIAG_ISR_MAX];
static volatile uint8_t isrL[DIAG_ISR_MAX];
static volatile int64_t isrLastT = 0;  // last edge, any count (fix4 sweep "echo over" test)
static volatile uint8_t isrLastL = 0;

static void IRAM_ATTR echoIsr() {
  if (!isrArmed) return;
  const int64_t t = esp_timer_get_time();
  const uint8_t lvl = (REG_READ(GPIO_IN_REG) >> PIN_ECHO) & 1u;
  const uint8_t n = isrN;
  if (n < DIAG_ISR_MAX) {
    isrT[n] = t;
    isrL[n] = lvl;
    isrN = n + 1;
  }
  if (isrCount < 255) isrCount = isrCount + 1;
  isrLastT = t;
  isrLastL = lvl;
}

static_assert(CONFIG_AJ_SR04M_TRIGGER_PIN == PIN_TRIG, "aj_sr04m TRIG pin must match config.h");
static_assert(CONFIG_AJ_SR04M_ECHO_PIN == PIN_ECHO, "aj_sr04m ECHO pin must match config.h");

static void startSr04() {
  const esp_err_t e = aj_sr04m_init();
  if (e == ESP_OK) sr04 = aj_sr04m_get_handle(0);
  if (sr04) LOG("aj_sr04m v0.3.0 RMT capture ready (TRIG %d ECHO %d, trig %d us)\n", PIN_TRIG, PIN_ECHO, AJ_SR04M_MODE1_TRIGGER_US);
  else LOG("aj_sr04m init failed (%s): diagnostic falls back to pulseIn\n", esp_err_to_name(e));
}

static void diagDecodeRmt(DiagPing& p) {
  const aj_sr04m_sensor_t* sen = (const aj_sr04m_sensor_t*)sr04;
  const size_t n = sen->rx_num_symbols;
  p.trunc = n >= 64 ? 1 : 0;  // AJ_SR04M_RMT_NUM_SYMBOLS
  for (size_t i = 0; i < n; i++) {
    const rmt_symbol_word_t& w = sen->rx_buffer[i];
    const uint16_t lv[2] = {(uint16_t)w.level0, (uint16_t)w.level1};
    const uint16_t du[2] = {(uint16_t)w.duration0, (uint16_t)w.duration1};
    for (int k = 0; k < 2; k++) {
      if (!du[k]) continue;
      if (lv[k]) {
        if (!p.us) p.us = du[k];
        if (p.pulses < 255) p.pulses++;
      }
      if (p.nRuns < DIAG_RUNS) p.runs[p.nRuns++] = (uint16_t)((lv[k] << 15) | (du[k] & 0x7FFF));
    }
  }
}

static void diagPing(uint32_t now) {
  DiagPing p;
  memset(&p, 0, sizeof(p));
  p.seq = ++diagSeq;
  p.t = now;
  p.lib = -1;
  p.libMm = -1;
  p.riseUs = DIAG_NONE;
  p.fallUs = DIAG_NONE;
  p.use = '-';
  p.pre = digitalRead(PIN_ECHO) == HIGH ? 1 : 0;
  isrN = 0;
  isrCount = 0;
  isrArmed = true;
  const int64_t tCall = esp_timer_get_time();
  int64_t tEnd = tCall;
  if (sr04) {
    p.src = 0;
    ((aj_sr04m_sensor_t*)sr04)->rx_num_symbols = 0;  // so a timed-out read shows nothing stale
    const esp_err_t e = aj_sr04m_trigger(sr04);       // arms RMT, then TRIG high 20 us
    tEnd = esp_timer_get_time();
    if (e != ESP_OK) {
      p.lib = -2;
    } else {
      int16_t mm = -1;
      const aj_sr04m_dist_status_t st = aj_sr04m_read_distance(sr04, &mm);  // waits for the capture
      p.lib = (int8_t)st;
      p.libMm = st == AJ_SR04M_DIST_OK ? mm : -1;
      diagDecodeRmt(p);
    }
  } else {
    p.src = 1;
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(4);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(20);
    digitalWrite(PIN_TRIG, LOW);
    tEnd = esp_timer_get_time();
    const unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000UL);
    p.us = us > 65535 ? 65535 : (uint16_t)us;
    p.pulses = us ? 1 : 0;
    delay(2);
  }
  isrArmed = false;
  p.trigCallUs = (uint16_t)((tEnd - tCall) > 65535 ? 65535 : (tEnd - tCall));
  p.isrEdges = isrCount;
  const uint8_t ni = isrN < DIAG_ISR_MAX ? isrN : DIAG_ISR_MAX;
  for (uint8_t i = 0; i < ni; i++) {
    const int32_t rel = (int32_t)(isrT[i] - tEnd);
    p.isrT[i] = rel;
    p.isrL[i] = isrL[i];
    if (isrL[i] && p.riseUs == DIAG_NONE) p.riseUs = rel;
    else if (!isrL[i] && p.riseUs != DIAG_NONE && p.fallUs == DIAG_NONE) p.fallUs = rel;
  }
  p.nIsr = ni;

  // One sample per ping, same checks as normal mode (90/20 window, near gate).
  const float cm = p.us ? (float)p.us / 58.2f : NAN;
  rawCm = cm;
  const float d = (p.us >= 1164 && p.us <= 24000) ? cm : NAN;
  if (isnan(d)) p.use = '-';
  else if (echoNear(d)) p.use = 'n';
  else if (!echoOk(d, false)) p.use = 'w';
  else p.use = 'v';
  if (p.use == 'v') {
    diagValid[diagValidI] = d;
    diagValidI = (diagValidI + 1) % DIAG_MED_N;
    if (diagValidN < DIAG_MED_N) diagValidN++;
    float tmp[DIAG_MED_N];
    for (uint8_t i = 0; i < diagValidN; i++) tmp[i] = diagValid[i];
    sortFloats(tmp, diagValidN);
    smoothCm = quantile(tmp, diagValidN, 0.5f);
    spreadCm = tmp[diagValidN - 1] - tmp[0];
    readingStable = diagValidN >= 3 && spreadCm <= 3.0f;
    lastAccept = now;
  }
  diagRing[diagI] = p;
  diagI = (diagI + 1) % DIAG_RING;
  if (diagN < DIAG_RING) diagN++;
  unsigned nNear = 0, nValid = 0;
  for (uint8_t i = 0; i < diagN; i++) {
    if (diagRing[i].use == 'n') nNear++;
    if (diagRing[i].use == 'v') nValid++;
  }
  lastNearPct = (uint8_t)((100u * nNear) / diagN);
  lastValidPct = (uint8_t)((100u * nValid) / diagN);

  char runs[150];
  size_t o = 0;
  runs[0] = 0;
  for (uint8_t i = 0; i < p.nRuns && o < sizeof(runs) - 12; i++) {
    o += snprintf(runs + o, sizeof(runs) - o, " %c%u", (p.runs[i] >> 15) ? 'H' : 'L', (unsigned)(p.runs[i] & 0x7FFF));
  }
  char rise[12], fall[12];
  if (p.riseUs == DIAG_NONE) strcpy(rise, "none"); else snprintf(rise, sizeof(rise), "%ld", (long)p.riseUs);
  if (p.fallUs == DIAG_NONE) strcpy(fall, "none"); else snprintf(fall, sizeof(fall), "%ld", (long)p.fallUs);
  LOG("DIAG #%lu %s pre=%u us=%u cm=%.1f pulses=%u rise=%s fall=%s isr=%u lib=%d/%dmm trig=%uus use=%c med=%.1f%s runs:%s\n",
      (unsigned long)p.seq, p.src ? "pulsein" : "rmt", p.pre, (unsigned)p.us, isnan(cm) ? -1.0f : cm, (unsigned)p.pulses,
      rise, fall, (unsigned)p.isrEdges, (int)p.lib, (int)p.libMm, (unsigned)p.trigCallUs, p.use,
      isnan(smoothCm) ? -1.0f : smoothCm, p.trunc ? " TRUNC" : "", runs);
}

static void serviceDiag(uint32_t now) {
  static uint32_t lastPingAt = 0;
  if (lastPingAt && (uint32_t)(now - lastPingAt) < DIAG_GAP_MS) return;
  lastPingAt = now;
  diagPing(now);
}

static String diagJson() {
  String s;
  s.reserve(9000);
  s = "{\"fw\":\"" FW_VERSION "\",\"mode\":\"";
  s += rangeMode != 1 ? "off" : (sr04 ? "rmt" : "pulsein");
  s += "\",\"gap_ms\":" + String((unsigned long)DIAG_GAP_MS);
  s += ",\"trig_us\":" + String((int)AJ_SR04M_MODE1_TRIGGER_US);
  s += ",\"idle_ms\":30,\"tick_us\":1,\"us_per_cm\":58.2";
  s += ",\"gate\":" + String(nearGateCm(), 1);
  s += ",\"lvl\":";
  s += levelWet ? "1" : "0";
  s += ",\"cm\":";
  s += isnan(smoothCm) ? "-1" : String(smoothCm, 1);
  s += ",\"valid_n\":" + String((unsigned)diagValidN);
  s += ",\"fault\":";
  s += sensorFault ? "1" : "0";
  s += ",\"pings\":" + String((unsigned long)diagSeq);
  s += ",\"now\":" + String((unsigned long)millis());
  s += ",\"last\":[";
  for (uint8_t k = 0; k < diagN; k++) {  // newest first
    const DiagPing& p = diagRing[(diagI + DIAG_RING - 1 - k) % DIAG_RING];
    if (k) s += ",";
    s += "{\"n\":" + String((unsigned long)p.seq);
    s += ",\"t\":" + String((unsigned long)p.t);
    s += ",\"src\":\"";
    s += p.src ? "pulsein" : "rmt";
    s += "\",\"pre\":" + String((unsigned)p.pre);
    s += ",\"us\":" + String((unsigned)p.us);
    s += ",\"cm\":";
    s += p.us ? String(p.us / 58.2f, 1) : "-1";
    s += ",\"pulses\":" + String((unsigned)p.pulses);
    s += ",\"runs\":[";
    for (uint8_t i = 0; i < p.nRuns; i++) {
      if (i) s += ",";
      s += "[" + String((unsigned)(p.runs[i] >> 15)) + "," + String((unsigned)(p.runs[i] & 0x7FFF)) + "]";
    }
    s += "],\"trunc\":" + String((unsigned)p.trunc);
    s += ",\"rise_us\":";
    appendI32(s, p.riseUs);
    s += ",\"fall_us\":";
    appendI32(s, p.fallUs);
    s += ",\"isr_edges\":" + String((unsigned)p.isrEdges);
    s += ",\"isr\":[";
    for (uint8_t i = 0; i < p.nIsr; i++) {
      if (i) s += ",";
      s += "[" + String((unsigned)p.isrL[i]) + "," + String((long)p.isrT[i]) + "]";
    }
    s += "],\"lib\":" + String((int)p.lib);
    s += ",\"lib_mm\":" + String((int)p.libMm);
    s += ",\"trig_call_us\":" + String((unsigned)p.trigCallUs);
    s += ",\"use\":\"";
    s += p.use;
    s += "\"}";
  }
  s += "]}";
  return s;
}

// ---------------------------------------------------------------------------
// fix4 gap sweep (TANK_RANGE_MODE 2 / console "MODE 2").
// Own RMT RX channel on ECHO (1 us ticks, glitches < 1 us dropped, capture ends
// SWEEP_IDLE_MS after the last edge) plus the GPIO interrupt (echoIsr), which
// stays armed for the whole gap so every edge between two triggers is counted.
// A ping is finalised just before the next trigger, so for fixed gaps it holds
// everything that happened in the gap.
// Record flags (CSV "flags"):
static const uint8_t SF_RMT_DONE = 0x01;   // RMT capture finished (idle seen)
static const uint8_t SF_RMT_ABORT = 0x02;  // RMT still capturing at the next trigger, stopped
static const uint8_t SF_TRUNC = 0x04;      // RMT buffer full
static const uint8_t SF_IRR_PAUSE = 0x08;  // irr80: temperature read + pause right before this ping
static const uint8_t SF_FIRST_ISR = 0x10;  // first_us taken from interrupt edges (no RMT pulse)
static const uint8_t SF_ISR_OVF = 0x20;    // more edges than stored
static const uint8_t SF_TEMP_GAP = 0x40;   // board temperature read inside the gap before this ping
static const uint8_t SF_RMT_ERR = 0x80;    // rmt_receive failed
static const uint16_t SW_NONE = 0xFFFF;
static const int SW_RUNS = 6;
static const int SW_ISR = 4;
struct SweepRec {     // 48 bytes
  uint32_t seq;
  uint32_t tMs;       // millis() at the trigger
  uint32_t gapUs;     // actual trigger-to-trigger gap, 0 = first ping after a (re)start
  uint16_t riseUs;    // first ECHO rise after TRIG low (interrupt), SW_NONE = none
  uint16_t fallUs;    // fall after that rise
  uint16_t firstUs;   // first HIGH width, 0 = no pulse
  uint8_t step;
  uint8_t flags;
  uint8_t pre;        // ECHO already HIGH at the trigger
  uint8_t pulses;     // HIGH runs in the RMT capture (or rises seen by the interrupt)
  uint8_t isrEdges;   // all interrupt edges in the gap (max 255)
  uint8_t nRuns;
  uint16_t runs[SW_RUNS];  // bit 15 = level, 0-14 = us
  uint8_t nIsr;
  uint8_t isrLv;      // bit i = level after edge i
  uint16_t isr[SW_ISR];    // edge time after TRIG low, us (65535 = later)
};
struct SweepStat {
  uint32_t n, multi, aborted, noRise;
  uint32_t hist[7];   // <20, 20-25, 25-33, 33-45, 45-100, >=100 cm, no echo
  uint32_t gapMin, gapMax;
  uint64_t gapSum;
  uint32_t gapN;
  uint64_t riseSum;
  uint32_t riseN;
  float last[101];    // last 101 echo distances, for the median
  uint8_t lastN, lastI;
};
struct SweepSample {
  float cm;
  char use;
  uint16_t targetMs;
  uint8_t irregular;
};
static SweepRec* sweepRing = nullptr;
static uint32_t sweepCap = 0;
static bool sweepPsram = false;
static uint32_t sweepFreeHeap = 0;
static SweepStat sweepStats[SWEEP_NSTEPS];
static portMUX_TYPE sweepMux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t sweepQ = nullptr;
static rmt_channel_handle_t swRx = nullptr;
static rmt_symbol_word_t swSym[48];
static volatile size_t swSymN = 0;
static volatile bool swDone = false;
static volatile uint32_t sweepCycleMs = 0;

static bool IRAM_ATTR swRxDone(rmt_channel_handle_t, const rmt_rx_done_event_data_t* ed, void*) {
  swSymN = ed->num_symbols;
  swDone = true;
  return false;
}

// Still capturing (no idle seen yet): stop it so the next rmt_receive() works.
static void swStopIfBusy() {
  if (swDone || !swRx) return;
  rmt_disable(swRx);
  rmt_enable(swRx);
}

static bool swArm() {
  swDone = false;
  swSymN = 0;
  rmt_receive_config_t rc = {};
  rc.signal_range_min_ns = 1000;
  rc.signal_range_max_ns = (uint32_t)SWEEP_IDLE_MS * 1000000u;
  return rmt_receive(swRx, swSym, sizeof(swSym), &rc) == ESP_OK;
}

static bool startSweepHw() {
  if (swRx) return true;
  rmt_rx_channel_config_t cc = {};
  cc.clk_src = RMT_CLK_SRC_DEFAULT;
  cc.resolution_hz = 1000000;
  cc.mem_block_symbols = 48;
  cc.gpio_num = (gpio_num_t)PIN_ECHO;
  if (rmt_new_rx_channel(&cc, &swRx) != ESP_OK) {
    swRx = nullptr;
    return false;
  }
  rmt_rx_event_callbacks_t cb = {};
  cb.on_recv_done = swRxDone;
  if (rmt_rx_register_event_callbacks(swRx, &cb, nullptr) != ESP_OK || rmt_enable(swRx) != ESP_OK) {
    rmt_del_channel(swRx);
    swRx = nullptr;
    return false;
  }
  return true;
}

static void sweepAlloc() {
  if (sweepRing) return;
  if (psramFound()) {
    sweepRing = (SweepRec*)heap_caps_malloc((size_t)SWEEP_REC_PSRAM * sizeof(SweepRec), MALLOC_CAP_SPIRAM);
    if (sweepRing) {
      sweepCap = SWEEP_REC_PSRAM;
      sweepPsram = true;
    }
  }
  if (!sweepRing) {
    // Keep at least 90 KB of internal heap for WiFi, HTTP and OTA.
    const uint32_t freeNow = ESP.getFreeHeap();
    const uint32_t keep = 90u * 1024u;
    uint32_t n = freeNow > keep ? (freeNow - keep) / sizeof(SweepRec) : 0;
    if (n > SWEEP_REC_INTERNAL) n = SWEEP_REC_INTERNAL;
    if (n < 100) n = 100;
    sweepRing = (SweepRec*)malloc(n * sizeof(SweepRec));
    if (sweepRing) sweepCap = n;
  }
  sweepFreeHeap = ESP.getFreeHeap();
  LOG("sweep ring: %lu records (%s), free heap %lu\n", (unsigned long)sweepCap, sweepPsram ? "PSRAM" : "internal",
      (unsigned long)sweepFreeHeap);
}

static int sweepBucket(uint16_t us) {
  if (!us) return 6;
  const float cm = us / 58.2f;
  if (cm < 20) return 0;
  if (cm < 25) return 1;
  if (cm < 33) return 2;
  if (cm < 45) return 3;
  if (cm < 100) return 4;
  return 5;
}

// Pending ping: what the task knows between its trigger and the next one.
struct SweepPending {
  int64_t tTrig;
  uint32_t tMs;
  uint32_t gapUs;
  uint8_t step;
  uint8_t pre;
  uint8_t flags;
};

static void sweepFinalize(const SweepPending& pp) {
  SweepRec r;
  memset(&r, 0, sizeof(r));
  r.tMs = pp.tMs;
  r.gapUs = pp.gapUs;
  r.step = pp.step;
  r.pre = pp.pre;
  r.flags = pp.flags;
  r.riseUs = SW_NONE;
  r.fallUs = SW_NONE;
  if (swDone) {
    r.flags |= SF_RMT_DONE;
    const size_t n = swSymN;
    if (n >= 48) r.flags |= SF_TRUNC;
    for (size_t i = 0; i < n; i++) {
      const uint16_t lv[2] = {(uint16_t)swSym[i].level0, (uint16_t)swSym[i].level1};
      const uint16_t du[2] = {(uint16_t)swSym[i].duration0, (uint16_t)swSym[i].duration1};
      for (int k = 0; k < 2; k++) {
        if (!du[k]) continue;
        if (lv[k]) {
          if (!r.firstUs) r.firstUs = du[k];
          if (r.pulses < 255) r.pulses++;
        }
        if (r.nRuns < SW_RUNS) r.runs[r.nRuns++] = (uint16_t)((lv[k] << 15) | (du[k] & 0x7FFF));
      }
    }
  } else if (!(r.flags & SF_RMT_ERR)) {
    r.flags |= SF_RMT_ABORT;
  }
  const uint8_t cnt = isrCount;
  const uint8_t ni = isrN < DIAG_ISR_MAX ? isrN : DIAG_ISR_MAX;
  r.isrEdges = cnt;
  if (cnt > ni) r.flags |= SF_ISR_OVF;
  uint8_t rises = 0;
  int32_t rise = -1, fall = -1;
  for (uint8_t i = 0; i < ni; i++) {
    int64_t rel = isrT[i] - pp.tTrig;
    if (rel < 0) rel = 0;
    const uint16_t t16 = rel > 65535 ? 65535 : (uint16_t)rel;
    if (isrL[i]) {
      rises++;
      if (rise < 0) rise = (int32_t)rel;
    } else if (rise >= 0 && fall < 0) {
      fall = (int32_t)rel;
    }
    if (r.nIsr < SW_ISR) {
      if (isrL[i]) r.isrLv |= (uint8_t)(1u << r.nIsr);
      r.isr[r.nIsr++] = t16;
    }
  }
  if (rise >= 0) r.riseUs = rise > 65534 ? 65534 : (uint16_t)rise;
  if (fall >= 0) r.fallUs = fall > 65534 ? 65534 : (uint16_t)fall;
  if (!r.firstUs && rise >= 0 && fall > rise) {
    r.firstUs = (uint16_t)((fall - rise) > 65535 ? 65535 : (fall - rise));
    r.flags |= SF_FIRST_ISR;
  }
  if (!(r.flags & SF_RMT_DONE) && rises > r.pulses) r.pulses = rises;

  // Stats per step (read by /api/sweep without a lock; a torn counter is harmless).
  SweepStat& st = sweepStats[r.step];
  st.n++;
  if (r.pulses > 1) st.multi++;
  if (r.flags & SF_RMT_ABORT) st.aborted++;
  if (r.riseUs == SW_NONE) st.noRise++;
  st.hist[sweepBucket(r.firstUs)]++;
  if (r.gapUs) {
    if (!st.gapN || r.gapUs < st.gapMin) st.gapMin = r.gapUs;
    if (r.gapUs > st.gapMax) st.gapMax = r.gapUs;
    st.gapSum += r.gapUs;
    st.gapN++;
  }
  if (r.riseUs != SW_NONE) {
    st.riseSum += r.riseUs;
    st.riseN++;
  }
  const float cm = r.firstUs ? r.firstUs / 58.2f : NAN;
  if (r.firstUs) {
    st.last[st.lastI] = cm;
    st.lastI = (st.lastI + 1) % 101;
    if (st.lastN < 101) st.lastN++;
  }

  portENTER_CRITICAL(&sweepMux);
  r.seq = sweepSeq + 1;
  sweepSeq = r.seq;
  if (sweepRing) sweepRing[(r.seq - 1) % sweepCap] = r;
  portEXIT_CRITICAL(&sweepMux);

  // Same checks as normal mode (90/20 window, near gate); loop() decides the display.
  SweepSample s;
  s.cm = cm;
  const float d = (r.firstUs >= 1164 && r.firstUs <= 24000) ? cm : NAN;
  if (isnan(d)) s.use = '-';
  else if (echoNear(d)) s.use = 'n';
  else if (!echoOk(d, false)) s.use = 'w';
  else s.use = 'v';
  s.targetMs = SWEEP_STEPS[r.step].gapMs;
  s.irregular = SWEEP_STEPS[r.step].irregular;
  if (sweepQ) xQueueSend(sweepQ, &s, 0);
}

static bool sweepEchoOver(int64_t /*tTrig*/, int64_t nowUs) {
  // Echo seen and the line quiet and LOW for SWEEP_IDLE_MS.
  if (isrN == 0) return false;
  const uint8_t last = (isrN < DIAG_ISR_MAX ? isrN : DIAG_ISR_MAX) - 1;
  bool rose = false;
  for (uint8_t i = 0; i <= last; i++) if (isrL[i]) rose = true;
  if (!rose || isrLastL) return false;
  return nowUs - isrLastT >= (int64_t)SWEEP_IDLE_MS * 1000;
}

static void sweepWaitUntil(int64_t target) {
  for (;;) {
    const int64_t left = target - esp_timer_get_time();
    if (left <= 0) return;
    if (left > 2500) vTaskDelay(pdMS_TO_TICKS((uint32_t)((left - 1500) / 1000)));
    else {
      esp_rom_delay_us((uint32_t)left);
      return;
    }
  }
}

static void sweepTask(void*) {
  vTaskDelay(pdMS_TO_TICKS(3000));
  SweepPending pp;
  bool have = false;
  int64_t lastTrig = 0;
  int64_t lastTemp = 0;
  int64_t cycleStart = esp_timer_get_time();
  uint16_t inStep = 0;
  for (;;) {
    if (rangeMode != 2 || sweepPause || !swRx) {
      if (have) {
        sweepFinalize(pp);
        swStopIfBusy();
        have = false;
      }
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    const SweepStep& stp = SWEEP_STEPS[sweepStepIdx];
    uint8_t flags = 0;
    if (have) {
      if (stp.gapMs == 0) {
        // ASAP: wait for the echo to end (or the window to pass), then the guard.
        for (;;) {
          const int64_t now = esp_timer_get_time();
          if (sweepEchoOver(pp.tTrig, now) || now - pp.tTrig >= (int64_t)SWEEP_MAX_WIN_MS * 1000) break;
          vTaskDelay(1);
        }
        sweepWaitUntil(esp_timer_get_time() + SWEEP_GUARD_US);
      } else {
        const int64_t target = lastTrig + (int64_t)stp.gapMs * 1000;
        const bool irrEvent = stp.irregular && esp_timer_get_time() - lastTemp >= (int64_t)SWEEP_IRR_EVERY_MS * 1000;
        if (!stp.irregular && target - esp_timer_get_time() > 25000 &&
            esp_timer_get_time() - lastTemp >= 2000000) {
          // Clean steps: read the board temperature in the middle of a long gap.
          sweepWaitUntil(lastTrig + 20000);
          sampleBoardTemp();
          lastTemp = esp_timer_get_time();
          flags |= SF_TEMP_GAP;
        }
        sweepWaitUntil(target);
        if (irrEvent) {
          // Old firmware: temperature read every 2 s right before a ping.
          sampleBoardTemp();
          lastTemp = esp_timer_get_time();
          if (SWEEP_IRR_EXTRA_MS) vTaskDelay(pdMS_TO_TICKS(SWEEP_IRR_EXTRA_MS));
          flags |= SF_IRR_PAUSE;
        }
      }
      sweepFinalize(pp);
      swStopIfBusy();
    }
    // Trigger.
    const uint8_t pre = digitalRead(PIN_ECHO) == HIGH ? 1 : 0;
    if (!swArm()) flags |= SF_RMT_ERR;
    isrArmed = false;
    isrN = 0;
    isrCount = 0;
    isrLastL = pre;
    isrArmed = true;
    digitalWrite(PIN_TRIG, HIGH);
    esp_rom_delay_us(20);
    digitalWrite(PIN_TRIG, LOW);
    const int64_t t = esp_timer_get_time();
    pp.tTrig = t;
    pp.tMs = millis();
    pp.gapUs = have ? (uint32_t)((t - lastTrig) > 0xFFFFFFFFLL ? 0xFFFFFFFFu : (t - lastTrig)) : 0;
    pp.step = sweepStepIdx;
    pp.pre = pre;
    pp.flags = flags;
    lastTrig = t;
    have = true;
    if (++inStep >= stp.pings) {
      inStep = 0;
      const SweepStat& st = sweepStats[sweepStepIdx];
      LOG("SWEEP step %s done: total n=%lu gap avg %lu us, rise avg %lu us, multi %lu, none %lu\n", stp.name,
          (unsigned long)st.n, (unsigned long)(st.gapN ? st.gapSum / st.gapN : 0),
          (unsigned long)(st.riseN ? st.riseSum / st.riseN : 0), (unsigned long)st.multi, (unsigned long)st.hist[6]);
      uint8_t nx = sweepStepIdx + 1;
      if (nx >= SWEEP_NSTEPS) {
        nx = 0;
        sweepCycle = sweepCycle + 1;
        sweepCycleMs = (uint32_t)((t - cycleStart) / 1000);
        cycleStart = t;
      }
      sweepStepIdx = nx;  // the next gap already uses the new step's timing
    }
  }
}

static void startSweep() {
  if (!sweepQ) sweepQ = xQueueCreate(64, sizeof(SweepSample));
  sweepAlloc();
  if (!startSweepHw()) {
    LOGLN("sweep: RMT RX channel failed, sweep off");
    return;
  }
  static bool taskUp = false;
  if (!taskUp) {
    taskUp = xTaskCreatePinnedToCore(sweepTask, "sweep", 6144, nullptr, 2, nullptr, 1) == pdPASS;
  }
  LOG("sweep: %d steps, %d pings/step, idle %d ms, ASAP window %d ms\n", SWEEP_NSTEPS, SWEEP_PINGS_PER_STEP,
      SWEEP_IDLE_MS, SWEEP_MAX_WIN_MS);
}

// loop(): display from sweep pings. Only steps with gap >= SWEEP_DISPLAY_MIN_GAP_MS
// (not irr80) count; a value shows only when 3+ valid pings from the last 30 s
// exist, as their median. Otherwise "--", and fault after 60 s.
static void serviceSweepDisplay(uint32_t now) {
  static float val[DIAG_MED_N];
  static uint32_t at[DIAG_MED_N];
  static uint8_t vn = 0, vi = 0;
  static char uses[100];
  static uint8_t un = 0, ui = 0;
  static uint32_t lastCalc = 0;
  bool changed = false;
  SweepSample s;
  while (sweepQ && xQueueReceive(sweepQ, &s, 0) == pdTRUE) {
    rawCm = s.cm;
    uses[ui] = s.use;
    ui = (ui + 1) % 100;
    if (un < 100) un++;
    if (s.use == 'v' && !s.irregular && s.targetMs >= SWEEP_DISPLAY_MIN_GAP_MS) {
      val[vi] = s.cm;
      at[vi] = now;
      vi = (vi + 1) % DIAG_MED_N;
      if (vn < DIAG_MED_N) vn++;
      changed = true;
    }
  }
  if (!changed && now - lastCalc < 1000) return;
  lastCalc = now;
  unsigned nNear = 0, nValid = 0;
  for (uint8_t i = 0; i < un; i++) {
    if (uses[i] == 'n') nNear++;
    if (uses[i] == 'v') nValid++;
  }
  lastNearPct = un ? (uint8_t)((100u * nNear) / un) : 0;
  lastValidPct = un ? (uint8_t)((100u * nValid) / un) : 0;
  float tmp[DIAG_MED_N];
  uint8_t n = 0;
  for (uint8_t i = 0; i < vn; i++) {
    if (now - at[i] <= 30000) tmp[n++] = val[i];
  }
  if (n >= 3) {
    sortFloats(tmp, n);
    smoothCm = quantile(tmp, n, 0.5f);
    spreadCm = tmp[n - 1] - tmp[0];
    readingStable = spreadCm <= 3.0f;
    if (changed) lastAccept = now;
    diagValidN = n;
  } else {
    if (!isnan(smoothCm)) LOGLN("sweep display: fewer than 3 valid pings in 30 s, showing --");
    smoothCm = NAN;
    readingStable = false;
    diagValidN = 0;
  }
}

static void sweepCsvLine(char* b, size_t bn, const SweepRec& r) {
  char runs[64], isr[48];
  size_t o = 0;
  runs[0] = 0;
  for (uint8_t i = 0; i < r.nRuns; i++)
    o += snprintf(runs + o, sizeof(runs) - o, "%s%c%u", i ? ";" : "", (r.runs[i] >> 15) ? 'H' : 'L',
                  (unsigned)(r.runs[i] & 0x7FFF));
  o = 0;
  isr[0] = 0;
  for (uint8_t i = 0; i < r.nIsr; i++)
    o += snprintf(isr + o, sizeof(isr) - o, "%s%c%u", i ? ";" : "", ((r.isrLv >> i) & 1) ? 'R' : 'F',
                  (unsigned)r.isr[i]);
  char rise[8], fall[8], cm[10];
  if (r.riseUs == SW_NONE) rise[0] = 0; else snprintf(rise, sizeof(rise), "%u", (unsigned)r.riseUs);
  if (r.fallUs == SW_NONE) fall[0] = 0; else snprintf(fall, sizeof(fall), "%u", (unsigned)r.fallUs);
  if (r.firstUs) snprintf(cm, sizeof(cm), "%.1f", r.firstUs / 58.2f); else cm[0] = 0;
  snprintf(b, bn, "%lu,%lu,%s,%u,%lu,%u,%u,%s,%u,%s,%s,%u,%u,%s,%s\n", (unsigned long)r.seq, (unsigned long)r.tMs,
           SWEEP_STEPS[r.step].name, (unsigned)SWEEP_STEPS[r.step].gapMs, (unsigned long)r.gapUs, (unsigned)r.pre,
           (unsigned)r.firstUs, cm, (unsigned)r.pulses, rise, fall, (unsigned)r.isrEdges, (unsigned)r.flags, runs, isr);
}

// GET /api/sweep.csv?from=SEQ&max=N  (read-only). Streams stored pings with
// seq >= from (oldest kept if from is older), at most max (default 3000).
static void handleSweepCsv() {
  uint32_t from = server.hasArg("from") ? strtoul(server.arg("from").c_str(), nullptr, 10) : 0;
  uint32_t mx = server.hasArg("max") ? strtoul(server.arg("max").c_str(), nullptr, 10) : 3000;
  if (mx == 0 || mx > 20000) mx = 20000;
  portENTER_CRITICAL(&sweepMux);
  const uint32_t newest = sweepSeq;
  portEXIT_CRITICAL(&sweepMux);
  const uint32_t oldest = !sweepCap || newest == 0 ? 1 : (newest > sweepCap ? newest - sweepCap + 1 : 1);
  if (from < oldest) from = oldest;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("X-Sweep-Oldest", String((unsigned long)oldest));
  server.sendHeader("X-Sweep-Newest", String((unsigned long)newest));
  server.send(200, "text/csv", "");
  server.sendContent("seq,t_ms,step,target_ms,gap_us,pre,first_us,cm,pulses,rise_us,fall_us,isr_edges,flags,runs,isr\n");
  char chunk[1460];
  size_t cl = 0;
  uint32_t sent = 0;
  for (uint32_t q = from; sweepRing && q <= newest && sent < mx; q++, sent++) {
    SweepRec r;
    bool ok;
    portENTER_CRITICAL(&sweepMux);
    r = sweepRing[(q - 1) % sweepCap];
    ok = r.seq == q;  // overwritten meanwhile: skip
    portEXIT_CRITICAL(&sweepMux);
    if (!ok) continue;
    char line[200];
    sweepCsvLine(line, sizeof(line), r);
    const size_t ll = strlen(line);
    if (cl + ll >= sizeof(chunk)) {
      server.sendContent(chunk, cl);
      cl = 0;
    }
    memcpy(chunk + cl, line, ll);
    cl += ll;
  }
  if (cl) server.sendContent(chunk, cl);
  server.sendContent("");
}

// GET /api/sweep: summary per gap step since boot.
static String sweepJson() {
  String s;
  s.reserve(6000);
  s = "{\"fw\":\"" FW_VERSION "\",\"mode\":\"";
  s += rangeMode == 2 ? (swRx ? "sweep" : "sweep-failed") : "off";
  s += "\",\"paused\":";
  s += sweepPause ? "1" : "0";
  s += ",\"cap\":" + String((unsigned long)sweepCap);
  s += ",\"psram\":";
  s += sweepPsram ? "1" : "0";
  s += ",\"free_heap\":" + String((unsigned long)ESP.getFreeHeap());
  const uint32_t newest = sweepSeq;
  s += ",\"newest\":" + String((unsigned long)newest);
  s += ",\"oldest\":" + String((unsigned long)(newest > sweepCap ? newest - sweepCap + 1 : (newest ? 1 : 0)));
  s += ",\"cycle\":" + String((unsigned long)sweepCycle);
  s += ",\"cycle_ms\":" + String((unsigned long)sweepCycleMs);
  s += ",\"step\":\"";
  s += SWEEP_STEPS[sweepStepIdx].name;
  s += "\",\"idle_ms\":" + String(SWEEP_IDLE_MS);
  s += ",\"max_win_ms\":" + String(SWEEP_MAX_WIN_MS);
  s += ",\"guard_us\":" + String(SWEEP_GUARD_US);
  s += ",\"trig_us\":20,\"gate\":" + String(nearGateCm(), 1);
  s += ",\"lvl\":";
  s += levelWet ? "1" : "0";
  s += ",\"cm\":";
  s += isnan(smoothCm) ? "-1" : String(smoothCm, 1);
  s += ",\"steps\":[";
  static const char* HN[7] = {"lt20", "20_25", "25_33", "33_45", "45_100", "ge100", "none"};
  for (int i = 0; i < SWEEP_NSTEPS; i++) {
    const SweepStat& st = sweepStats[i];
    if (i) s += ",";
    s += "{\"name\":\"";
    s += SWEEP_STEPS[i].name;
    s += "\",\"target_ms\":" + String((unsigned)SWEEP_STEPS[i].gapMs);
    s += ",\"pings\":" + String((unsigned)SWEEP_STEPS[i].pings);
    s += ",\"n\":" + String((unsigned long)st.n);
    s += ",\"gap_us_min\":" + String((unsigned long)(st.gapN ? st.gapMin : 0));
    s += ",\"gap_us_avg\":" + String((unsigned long)(st.gapN ? st.gapSum / st.gapN : 0));
    s += ",\"gap_us_max\":" + String((unsigned long)st.gapMax);
    s += ",\"rise_us_avg\":" + String((unsigned long)(st.riseN ? st.riseSum / st.riseN : 0));
    s += ",\"hist\":{";
    for (int h = 0; h < 7; h++) {
      if (h) s += ",";
      s += "\"";
      s += HN[h];
      s += "\":" + String((unsigned long)st.hist[h]);
    }
    s += "},\"median_cm\":";
    float tmp[101];
    const uint8_t n = st.lastN;
    for (uint8_t k = 0; k < n; k++) tmp[k] = st.last[k];
    if (n) {
      sortFloats(tmp, n);
      s += String(quantile(tmp, n, 0.5f), 1);
    } else {
      s += "-1";
    }
    s += ",\"multi\":" + String((unsigned long)st.multi);
    s += ",\"aborted\":" + String((unsigned long)st.aborted);
    s += ",\"no_rise\":" + String((unsigned long)st.noRise);
    s += "}";
  }
  s += "]}";
  return s;
}

static const int HIGH_N = 21;
static const int COLLECT_MAX = 60;  // valid-echo buffer size
// With the near gate most pings can be rejected, so a batch may take up to
// MAX_TRIES pings (about 12 s at 80 ms) and needs only MIN_BATCH agreeing echoes.
static const int MAX_TRIES = 75;   // 75 x 200 ms = 15 s per batch at most
static const int CAL_TRIES = 40;   // calibration blocks the loop: 2 x 8 s at most
static const int MIN_BATCH = 5;
// 200 ms between ping starts (was 60, then 80). The datasheet asks for 60 ms or
// more "to prevent the influence of the transmitted signal on the echo signal".
// Live data at 80 ms: 88-98% of pings read 20.0-23.8 cm (the end of the module's
// blind window), and every reading outside that cluster (26-39 cm and <20 cm)
// came on the same phase of the loop's 2 s cycle, i.e. on the ping that follows
// the board-temperature read, which is a slightly longer gap. That fits a closed
// tank still ringing from the previous ping when the receiver opens. 200 ms gives
// the sound far more time to die away. Cost: a full 21-echo batch takes about
// 4.2 s instead of 1.7 s. This is a hypothesis to confirm with near_pct after flashing.
static const uint32_t PING_GAP_MS = 200;

// The nearer echo is a second reflection. Keep the farther cluster.
static int higherSide(const float* in, int n, float* out, int cap, bool* splitOut) {
  if (splitOut) *splitOut = false;
  if (n <= 0) return 0;
  float sorted[COLLECT_MAX];
  const int m = n < COLLECT_MAX ? n : COLLECT_MAX;
  for (int i = 0; i < m; i++) sorted[i] = in[i];
  sortFloats(sorted, m);
  int split = -1;
  float bestGap = 2.0f;
  for (int i = 2; i <= m - 4; i++) {
    const float gap = sorted[i + 1] - sorted[i];
    if (gap > bestGap) {
      bestGap = gap;
      split = i;
    }
  }
  int written = 0;
  if (split >= 0) {
    if (splitOut) *splitOut = true;
    const float cut = sorted[split];
    for (int i = 0; i < n && written < cap; i++) {
      if (in[i] > cut) out[written++] = in[i];
    }
    return written;
  }
  for (int i = 0; i < n && written < cap; i++) out[written++] = in[i];
  return written;
}

// Median, reject readings far from it, then average what remains.
static bool robustDistance(const float* in, int n, float* value, float* span) {
  if (n < MIN_BATCH || n > HIGH_N) return false;
  float work[HIGH_N];
  for (int i = 0; i < n; i++) work[i] = in[i];
  sortFloats(work, n);
  const float med = quantile(work, n, 0.5f);
  float dev[HIGH_N];
  for (int i = 0; i < n; i++) dev[i] = fabsf(work[i] - med);
  sortFloats(dev, n);
  float limit = quantile(dev, n, 0.5f) * 3.0f;
  if (limit < 0.4f) limit = 0.4f;
  float kept[HIGH_N];
  int k = 0;
  for (int i = 0; i < n; i++) {
    if (fabsf(work[i] - med) <= limit) kept[k++] = work[i];
  }
  if (k < 5) return false;
  sortFloats(kept, k);
  int trim = k / 10;
  if (trim < 1 && k >= 8) trim = 1;
  if (k - 2 * trim < 3) trim = 0;
  float sum = 0;
  for (int i = trim; i < k - trim; i++) sum += kept[i];
  *value = sum / (float)(k - 2 * trim);
  *span = kept[k - trim - 1] - kept[trim];
  return true;
}

static bool blockingBatch(float* value, float* span, bool calibrate) {
  float valid[COLLECT_MAX];
  float high[COLLECT_MAX];
  int n = 0;
  for (int i = 0; i < CAL_TRIES && higherSide(valid, n, high, COLLECT_MAX, nullptr) < HIGH_N; i++) {
    const float d = pingCm();
    if (echoOk(d, calibrate) && n < COLLECT_MAX) valid[n++] = d;
    if (i + 1 < CAL_TRIES) delay(PING_GAP_MS);
  }
  float use[HIGH_N];
  const int hn = higherSide(valid, n, high, COLLECT_MAX, nullptr);
  const int useN = hn > HIGH_N ? HIGH_N : hn;
  if (useN < 8) return false;  // calibration still wants 8+ echoes
  const int start = hn - useN;
  for (int i = 0; i < useN; i++) use[i] = high[start + i];
  if (!robustDistance(use, useN, value, span)) return false;
  if (*span > (calibrate ? 1.5f : 2.5f)) return false;
  return true;
}

static bool captureLevel(float* measured, char* err, size_t errN) {
  float first = 0, second = 0, span = 0;
  if (!blockingBatch(&first, &span, true)) {
    snprintf(err, errN, "No steady echo from the water. Check the sensor, then try again");
    return false;
  }
  delay(80);
  if (!blockingBatch(&second, &span, true)) {
    snprintf(err, errN, "Sensor is jumping. Keep the water still and try again");
    return false;
  }
  if (fabsf(first - second) > 1.0f) {
    snprintf(err, errN, "Reading moved during calibration. Try again");
    return false;
  }
  *measured = (first + second) * 0.5f;
  return true;
}

static void acceptSample(float sample, float span, uint32_t now) {
  spreadCm = span;
  float ringMed = 0;
  float ringSpread = 0;
  bool snapped = false;
  if (distN >= 5 && ringStats(&ringMed, &ringSpread) && fabsf(sample - ringMed) > 8.0f) {
    if (!isnan(outAnchor) && fabsf(sample - outAnchor) <= 3.0f) outRun++;
    else outRun = 1;
    outAnchor = sample;
    if (outRun < 3) return;
    distN = 0;
    distI = 0;
    readingStable = false;
    tightSince = 0;
    snapped = true;
  }
  if (!isnan(smoothCm) && !snapped && smoothCm - sample > 0.35f) {
    if (!isnan(riseAnchor) && fabsf(sample - riseAnchor) <= 0.5f) riseRun++;
    else riseRun = 1;
    riseAnchor = sample;
    if (riseRun < 4) return;
  } else {
    riseRun = 0;
    riseAnchor = NAN;
  }
  distRing[distI] = sample;
  distI = (distI + 1) % DIST_RING;
  if (distN < DIST_RING) distN++;
  outRun = 0;
  outAnchor = NAN;
  lastAccept = now;
  if (snapped || isnan(smoothCm)) smoothCm = sample;
  else {
    const float alpha = (sample > smoothCm) ? 0.45f : 0.16f;
    smoothCm += alpha * (sample - smoothCm);
  }
  if (!ringStats(&ringMed, &ringSpread)) return;
  if (distN >= 5 && ringSpread <= 3.0f) {
    if (!tightSince) tightSince = now;
    if (now - tightSince >= 1500) readingStable = true;
  } else {
    tightSince = 0;
    readingStable = false;
  }
}

static void serviceRange(uint32_t now) {
  static float valid[COLLECT_MAX];
  static int validN = 0;
  static int tries = 0;
  static uint32_t lastPingAt = 0;
  if (lastPingAt && (uint32_t)(now - lastPingAt) < PING_GAP_MS) return;
  lastPingAt = now;
  const float d = pingCm();
  tries++;
  batchTries++;
  if (echoNear(d)) batchNear++;
  if (echoOk(d, false) && validN < COLLECT_MAX) {
    valid[validN++] = d;
    batchValid++;
  }
  float high[COLLECT_MAX];
  bool split = false;
  const int hn = higherSide(valid, validN, high, COLLECT_MAX, &split);
  if (hn < HIGH_N && tries < MAX_TRIES) return;
  float use[HIGH_N];
  const int useN = hn > HIGH_N ? HIGH_N : hn;
  const int start = hn - useN;
  for (int i = 0; i < useN; i++) use[i] = high[start + i];
  validN = 0;
  tries = 0;
  lastNearPct = batchTries ? (uint8_t)((100u * batchNear) / batchTries) : 0;
  lastValidPct = batchTries ? (uint8_t)((100u * batchValid) / batchTries) : 0;
  batchTries = batchNear = batchValid = 0;
  float sample = 0, span = 0;
  if (useN < MIN_BATCH || !robustDistance(use, useN, &sample, &span) || span > 2.5f) {
    if (lastAccept && now - lastAccept > 35000) {
      readingStable = false;
      tightSince = 0;
    }
    return;
  }
  // A batch that is only the nearer echo can be the false reflection seen in the
  // 5 minute sample, about 6 cm closer than the real surface. Hold it back, but
  // not forever: if NEAR_N batches in a row agree within 1 cm, the water really
  // is there (it rose while the sensor was unsteady) and the reading snaps to it.
  // The old code rejected every such batch for good and froze the reading.
  if (!split && !isnan(smoothCm) && smoothCm - sample > 3.0f) {
    if (nearRun > 0 && fabsf(sample - nearVals[nearRun - 1]) > 1.0f) nearRun = 0;
    nearVals[nearRun++] = sample;
    LOG("NEAR batch %.1f cm vs %.1f cm, run %u/%d\n", sample, smoothCm, (unsigned)nearRun, NEAR_N);
    if (nearRun < NEAR_N) return;
    float lo = nearVals[0], hi = nearVals[0], sum = 0;
    for (int i = 0; i < NEAR_N; i++) {
      if (nearVals[i] < lo) lo = nearVals[i];
      if (nearVals[i] > hi) hi = nearVals[i];
      sum += nearVals[i];
    }
    if (hi - lo > 1.5f) {  // drifting, not agreeing: drop the oldest and keep collecting
      for (int i = 1; i < NEAR_N; i++) nearVals[i - 1] = nearVals[i];
      nearRun = NEAR_N - 1;
      return;
    }
    // Snap. Seed the ring with the agreeing batches so the reading is steady
    // right away instead of reporting "unsteady" for another ~10 s.
    LOG("NEAR snap to %.1f cm (was %.1f)\n", sum / NEAR_N, smoothCm);
    distN = 0;
    distI = 0;
    for (int i = 0; i < NEAR_N; i++) {
      distRing[distI] = nearVals[i];
      distI = (distI + 1) % DIST_RING;
      distN++;
    }
    distRing[distI] = sample;
    distI = (distI + 1) % DIST_RING;
    distN++;
    smoothCm = sum / NEAR_N;
    spreadCm = hi - lo;
    outRun = 0;
    outAnchor = NAN;
    riseRun = 0;
    riseAnchor = NAN;
    nearRun = 0;
    lastAccept = now;
    readingStable = true;
    tightSince = now - 1500;
    return;
  }
  nearRun = 0;
  acceptSample(sample, span, now);
}

// No accepted sample for FAULT_MS: drop the stale value so nothing shows or
// sends it as a live reading. "ok" stays 0, "fault" is 1, cm and pct go to -1
// (the alarm node and the Android app already read -1 as "no value").
static void serviceFault(uint32_t now) {
  const bool bad = (uint32_t)(now - lastAccept) > faultMs();  // lastAccept 0: none since boot
  if (bad && !sensorFault) {
    sensorFault = true;
    smoothCm = NAN;
    distN = 0;
    distI = 0;
    readingStable = false;
    tightSince = 0;
    outRun = 0;
    outAnchor = NAN;
    riseRun = 0;
    riseAnchor = NAN;
    nearRun = 0;
    diagValidN = 0;
    diagValidI = 0;
    LOG("FAULT: no valid echo for %lu s, reading invalid\n", (unsigned long)(faultMs() / 1000));
  } else if (!bad && sensorFault) {
    sensorFault = false;
    LOGLN("FAULT cleared");
  }
}

// One status line every 5 s: enough to see the filter state over USB.
static void logRangeStatus(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 5000) return;
  last = now;
  LOG("RANGE sm=%.1f raw=%.1f spread=%.1f stable=%d fault=%d lvl=%d near%%=%u valid%%=%u gate=%.1f fw=%s\n",
      isnan(smoothCm) ? -1.0f : smoothCm, isnan(rawCm) ? -1.0f : rawCm, spreadCm, readingStable ? 1 : 0,
      sensorFault ? 1 : 0, levelWet ? 1 : 0, (unsigned)lastNearPct, (unsigned)lastValidPct, nearGateCm(), FW_VERSION);
}

static bool levelIsWet(uint32_t now) {
  static uint32_t since = 0;
  static bool wet = false;
  static bool rawHeld = false;
  const bool raw = digitalRead(PIN_LEVEL) == HIGH;
  if (raw != rawHeld) {
    rawHeld = raw;
    since = now;
  }
  if (now - since >= 1500 && wet != rawHeld) wet = rawHeld;
  return wet;
}

// Console lines (UART0 and USB CDC): "DEBUG 1" / "DEBUG 0" toggles raw ping logs.
// "RESET" clears the settings, and is accepted only on UART0 as before.
static void logRangeMode() {
  LOG("range mode %u: %s\n", (unsigned)rangeMode,
      rangeMode == 2 ? "gap sweep" : rangeMode == 1 ? "RMT diagnostic, 1 ping / 5 s" : "normal pulseIn batches");
}

static void handleLine(const char* line, bool fromUart) {
  if (fromUart && !strcasecmp(line, "RESET")) {
    clearCfg();
    ESP.restart();
  } else if (!strcasecmp(line, "DEBUG 1")) {
    dbgRaw = true;
    LOGLN("debug raw ping: on");
  } else if (!strcasecmp(line, "DEBUG 0")) {
    dbgRaw = false;
    LOGLN("debug raw ping: off");
  } else if (!strcasecmp(line, "DIAG 1") || !strcasecmp(line, "DIAG 0") || !strcasecmp(line, "MODE 0") ||
             !strcasecmp(line, "MODE 1") || !strcasecmp(line, "MODE 2")) {
    // Runtime switch, not saved: a reboot goes back to TANK_RANGE_MODE.
    rangeMode = (uint8_t)(line[5] - '0');
    if (rangeMode == 1 && !sr04) startSr04();
    if (rangeMode == 2) startSweep();
    smoothCm = NAN;
    distN = 0;
    distI = 0;
    diagValidN = 0;
    diagValidI = 0;
    readingStable = false;
    tightSince = 0;
    logRangeMode();
  }
}

static void pollPort(Stream& port, char* line, uint8_t& len, bool fromUart) {
  while (port.available()) {
    int c = port.read();
    if (c == '\n') {
      line[len] = 0;
      handleLine(line, fromUart);
      len = 0;
    } else if (c != '\r' && len < 31) {
      line[len++] = (char)c;
    }
  }
}

static void pollConsole() {
  static char uartLine[32];
  static uint8_t uartLen = 0;
  static char usbLine[32];
  static uint8_t usbLen = 0;
  pollPort(Serial0, uartLine, uartLen, true);
  pollPort(Serial, usbLine, usbLen, false);
}

// Real tank (Ajay, 2026-12-05): 100 cm deep, sensor on the lid. Water never goes
// under the outlet 10 cm off the bottom (EMPTY = 90 cm from the sensor) and never
// over the level sensor 20 cm under the lid (FULL = 20 cm). One time only, replace
// stored values that are known to be wrong (the 80/20.5 set on the page, the old
// 140/25 and 150/15 defaults, or an inch mix-up). Anything else Ajay typed is kept.
// Calibration on the web page keeps working after this.
static const uint8_t GEO_VER = 2;
static void migrateGeometry() {
  Preferences prefs;
  uint8_t geo = 0;
  if (prefs.begin("cfg", true)) {
    geo = prefs.getUChar("geo", 0);
    prefs.end();
  }
  if (geo >= GEO_VER) return;
  auto near2 = [](float a, float b) { return fabsf(a - b) < 0.2f; };
  const bool known = (near2(cfg.emptyCm, 80.0f) && near2(cfg.fullCm, 20.5f)) ||
                     (near2(cfg.emptyCm, 140.0f) && near2(cfg.fullCm, 25.0f)) ||
                     (near2(cfg.emptyCm, 150.0f) && near2(cfg.fullCm, 15.0f)) ||
                     (cfg.emptyCm >= 300.0f && cfg.emptyCm <= 400.0f);
  if (known && !(near2(cfg.emptyCm, 90.0f) && near2(cfg.fullCm, 20.0f))) {
    LOG("tank geometry: %.1f/%.1f -> 90.0/20.0 cm\n", cfg.emptyCm, cfg.fullCm);
    cfg.emptyCm = 90.0f;
    cfg.fullCm = 20.0f;
    saveCfg(cfg);
  } else {
    LOG("tank geometry kept: empty %.1f full %.1f cm\n", cfg.emptyCm, cfg.fullCm);
  }
  if (prefs.begin("cfg", false)) {
    prefs.putUChar("geo", GEO_VER);
    prefs.end();
  }
}

void setup() {
  Serial0.begin(115200);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(10);  // never stall the loop when no USB host is reading
  delay(200);
  LOG("boot %s\n", FW_VERSION);
  pageErr[0] = 0;
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_LEVEL, INPUT_PULLDOWN);
  loadCfg(cfg);
  loadTrim();
  if (fabsf(trimCm) > 0.05f && cfg.emptyCm > cfg.fullCm + 2.0f) {
    cfg.emptyCm += trimCm;
    cfg.fullCm += trimCm;
    trimCm = 0;
    saveCfg(cfg);
    saveTrim();
  }
  migrateGeometry();
  attachInterrupt(PIN_ECHO, echoIsr, CHANGE);
  if (rangeMode == 1) startSr04();
  logRangeMode();
  startRadio();
  startHttp();
  if (rangeMode == 2) startSweep();  // after the radio, so the ring size leaves heap for it
  chosenIps();
  LOG("open http://%s:%u\n", bleIp(), HTTP_PORT);
}

void loop() {
  static uint32_t lastSend = 0;
  const uint32_t now = millis();
  if (pollBootReset(cfg) == 1) LOGLN("BOOT 5s: settings cleared, release to restart");
  pollConsole();
  keepHotspot();
  if (cfg.mode == MODE_WIFI) serviceSta();
  else if (cfg.mode == MODE_LAN) serviceEth();
  server.handleClient();
  pollUdp();
  levelWet = levelIsWet(now);
  static uint32_t lastTemp = 0;
  if (rangeMode != 2 && (lastTemp == 0 || now - lastTemp >= 2000)) {  // sweep task reads it itself
    lastTemp = now;
    sampleBoardTemp();
  }
  if (rangeMode == 2) serviceSweepDisplay(now);
  else if (rangeMode == 1) serviceDiag(now);
  else serviceRange(now);
  serviceFault(now);
  logRangeStatus(now);
  if (cfg.mode != MODE_NONE && (lastSend == 0 || now - lastSend >= SEND_MS)) {
    lastSend = now;
    sendStatus(smoothCm, reportedPercent(), reportedOk());
  }
  blePublishIp(bleIp());
  if (rebootAt && (int32_t)(now - rebootAt) >= 0) ESP.restart();
}
