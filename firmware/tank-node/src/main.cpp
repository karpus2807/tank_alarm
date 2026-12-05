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

// Firmware version, shown in /api/status ("fw") and printed at boot.
// fix5-safe = the fix2 ranging code (pulseIn batches, 90/20, near gate 25 cm) again.
// The fix3/fix4 RMT diagnostic and gap sweep are NOT built in (see git history,
// commit 70f3ef7). fix4's 2000-record ring left too little heap for the web page.
#define FW_VERSION "tank-2026.12.05-fix5-safe"

// Raw ping debug lines (every ping). Off by default. Turn on at runtime with
// the console command "DEBUG 1" (USB or UART0) and off with "DEBUG 0".
#ifndef DEBUG_RAW_DEFAULT
#define DEBUG_RAW_DEFAULT 0
#endif
static bool dbgRaw = DEBUG_RAW_DEFAULT;

// Logs go to UART0 (Serial0) as before, and also to USB CDC (Serial) so a USB
// serial monitor on the board's USB port shows them.
static void logPrintf(const char* fmt, ...) {
  char b[200];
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
static const uint32_t FAULT_MS = 45000;  // 3 empty 15 s batches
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
  s += ",\"heap\":" + String((unsigned long)ESP.getFreeHeap());  // optional, fix5: free / largest block, bytes
  s += ",\"heap_max\":" + String((unsigned long)ESP.getMaxAllocHeap());
  s += ",\"near_pct\":";
  s += String((unsigned)lastNearPct);
  s += ",\"valid_pct\":";
  s += String((unsigned)lastValidPct);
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
  if (!captureLevel(&measured, err, errN)) return false;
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
    LOG("update %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      LOG("update begin %s\n", Update.errorString());
      return;
    }
    otaOk = true;
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!otaOk) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      otaOk = false;
      Update.abort();
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (!otaOk) return;
    otaOk = Update.end(true);
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    otaOk = false;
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

static void startHttp() {
  server.on("/", HTTP_GET, []() {
    pageErr[0] = 0;
    chosenIps();
    server.send(200, "text/html", portalPage(true, cfg, ipBuf, modeIpBuf, ""));
  });
  server.on("/api/status", HTTP_GET, []() {
    server.send(200, "application/json", statusJson());
  });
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
  const bool bad = (uint32_t)(now - lastAccept) > FAULT_MS;  // lastAccept 0: none since boot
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
    LOGLN("FAULT: no valid echo for 45 s, reading invalid");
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
  startRadio();
  startHttp();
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
  if (lastTemp == 0 || now - lastTemp >= 2000) {
    lastTemp = now;
    sampleBoardTemp();
  }
  serviceRange(now);
  serviceFault(now);
  logRangeStatus(now);
  if (cfg.mode != MODE_NONE && (lastSend == 0 || now - lastSend >= SEND_MS)) {
    lastSend = now;
    sendStatus(smoothCm, reportedPercent(), reportedOk());
  }
  blePublishIp(bleIp());
  if (rebootAt && (int32_t)(now - rebootAt) >= 0) ESP.restart();
}
