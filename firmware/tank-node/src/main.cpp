#include <Arduino.h>
#include <driver/temperature_sensor.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Update.h>
#include <ETH.h>
#include <BLEDevice.h>
#include <Preferences.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include <esp_task_wdt.h>
#include <esp_mac.h>
#include <soc/gpio_reg.h>
#include "config.h"
#include "app_config.h"
#include "ble_name.h"
#include "level_filter.h"

// Firmware version, shown in /api/status ("fw") and printed at boot.
// fix7-lab = fix6-robust + switchable echo tests (console "LAB n" / POST /lab, off at boot),
// see the "fix7 lab" block. Everything below about fix6 still applies.
// fix8-lab = fix7 + web page GET /lab with live knobs (gap, trigger width, window, blanking,
// batch/filter, temperature read, idle, capture mode, presets), live view, CSV, and
// Save/Reset in NVS namespace "lab" (never "cfg"). Normal ranging at boot unless saved with auto.
// fix6-robust = fix5-safe ranging (the fix2 code: pulseIn batches, 90/20, near gate
// 25 cm) plus OTA safety: rollback after a failed health check, streamed web page,
// /recovery page, POST /reboot, low-heap and loop/HTTP watchdogs.
// The fix3/fix4 RMT diagnostic and gap sweep are NOT built in (git commit 70f3ef7).
// fix9-strat = fix8 + project strategies on runtime /lab knobs (from public JSN-SR04T tank
// projects): valid range gate (min/max cm), ECHO pull (none/up/down), and a strategy stage
// after the batch: NewPing ping_median, collect-K-valid median, two-agree, median+EMA,
// jump reject, 1D Kalman. Per-ping and per-output share near 22 cm and 26-28 cm in /api/lab.
// Static RAM only (about 0.1 KB more than fix8). Normal ranging unchanged.
#define FW_VERSION "tank-2026.12.14-redesign3"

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

// Level tracker (redesign 2026-12-14), see level_filter.h.
static lf::Tracker tracker;
static float smoothCm = NAN;      // published level from the tracker (name kept for the lab code)
static float rawCm = NAN;         // last ping
static float spreadCm = 0;
static bool readingStable = false;
static uint32_t lastAccept = 0;   // last time the tracker saw an echo at the level
static float trimCm = 0;
static bool sensorFault = false;
static uint32_t pingCount = 0;
static uint8_t lastNearPct = 0;   // % of valid pings in the window that are NOT the water
static uint8_t lastValidPct = 0;  // % of pings with any echo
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

// ---- Wi-Fi link supervision (redesign 2026-12-14, same approach as the alarm wifi-fix) ----
// STA_NONE       no home Wi-Fi (LAN or hotspot mode): hotspot only, fixed channel.
// STA_CONNECTING station-only attempt with a hard timeout. The hotspot is OFF meanwhile,
//                so the single radio never has to serve two channels (the old code ran
//                AP+STA and re-scanned every 45 s, which broke the hotspot whenever the
//                router password was wrong).
// STA_UP         joined: hotspot + station (the hotspot follows the router channel).
// STA_FALLBACK   attempt failed or link lost: hotspot ONLY and a retry of the saved
//                Wi-Fi every STA_RETRY_MS, but never while somebody uses the page.
enum StaState : uint8_t { STA_NONE, STA_CONNECTING, STA_UP, STA_FALLBACK };
static StaState staState = STA_NONE;
static uint32_t staStateAt = 0;
static uint32_t staLostAt = 0;
static uint32_t lastHit = 0;  // last time somebody opened the config page
static const uint32_t STA_CONNECT_TIMEOUT_MS = 20000;
static const uint32_t STA_LOST_GRACE_MS = 15000;
static const uint32_t STA_RETRY_MS = 180000;
static const uint32_t STA_USER_IDLE_MS = 600000;
static const uint8_t AP_CHANNEL = 6;
static IPAddress staIp(0, 0, 0, 0);

static void apStart() {
  WiFi.softAPConfig(TANK_AP_IP, TANK_AP_IP, AP_MASK);
  ipToBuf(TANK_AP_IP, ipBuf, sizeof(ipBuf));
  if (!WiFi.softAP(TANK_SSID, cfg.apPass, AP_CHANNEL, 0, 4)) LOGLN("AP failed");
  else LOG("hotspot %s %s\n", TANK_SSID, ipBuf);
}

static bool apIsUp() { return (WiFi.getMode() & WIFI_MODE_AP) && WiFi.softAPIP() == TANK_AP_IP; }

static void staBegin() {
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.begin(cfg.ssid, cfg.pass);
  staState = STA_CONNECTING;
  staStateAt = millis();
  staTry = staStateAt;
  staUp = false;
  LOG("wifi -> %s (station only, %lu s)\n", cfg.ssid, (unsigned long)(STA_CONNECT_TIMEOUT_MS / 1000));
}

static void staFallback() {
  LOG("wifi failed (status %d): hotspot only, retry in %lu s\n", (int)WiFi.status(),
      (unsigned long)(STA_RETRY_MS / 1000));
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_AP);
  apStart();
  staState = STA_FALLBACK;
  staStateAt = millis();
  staUp = false;
  staIp = IPAddress((uint32_t)0);
}

static void startRadio() {
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setHostname("tank");
  ipToBuf(TANK_AP_IP, ipBuf, sizeof(ipBuf));
  if (cfg.mode == MODE_WIFI && cfg.ssid[0]) {
    staBegin();
  } else {
    WiFi.mode(WIFI_AP);
    apStart();
    staState = STA_NONE;
  }
  if (!wifiUdp) {
    UdpWifi.begin(GROUP_PORT);
    wifiUdp = true;
  }
}

static void keepHotspot() {
  static uint32_t checked = 0;
  const uint32_t now = millis();
  if (now - checked < 10000) return;
  checked = now;
  if (staState == STA_CONNECTING) return;  // off on purpose during a station attempt
  if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) return;
  if (apIsUp()) return;
  WiFi.mode(staState == STA_UP ? WIFI_AP_STA : WIFI_AP);
  apStart();
  LOGLN("hotspot restored");
}

static void serviceSta() {
  if (cfg.mode != MODE_WIFI || !cfg.ssid[0]) return;
  const uint32_t now = millis();
  switch (staState) {
    case STA_CONNECTING:
      if (WiFi.status() == WL_CONNECTED && WiFi.localIP()[0]) {
        staUp = true;
        staLostAt = 0;
        staState = STA_UP;
        staStateAt = now;
        staIp = WiFi.localIP();
        LOG("home ip %s\n", staIp.toString().c_str());
        WiFi.setAutoReconnect(true);  // ride out short router blips while connected
        WiFi.mode(WIFI_AP_STA);       // hotspot back, on the router's channel
        apStart();
      } else if (now - staStateAt >= STA_CONNECT_TIMEOUT_MS) {
        staFallback();
      }
      break;
    case STA_UP:
      if (WiFi.status() == WL_CONNECTED && WiFi.localIP()[0]) {
        staUp = true;
        staLostAt = 0;
        if (WiFi.localIP() != staIp) {
          staIp = WiFi.localIP();
          LOG("home ip %s\n", staIp.toString().c_str());
        }
      } else {
        staUp = false;
        if (!staLostAt) staLostAt = now;
        else if (now - staLostAt >= STA_LOST_GRACE_MS) {
          LOGLN("wifi lost, new attempt");
          staBegin();
        }
      }
      break;
    case STA_FALLBACK:
      if (now - staStateAt >= STA_RETRY_MS) {
        const bool userBusy = WiFi.softAPgetStationNum() > 0 && (now - lastHit) < STA_USER_IDLE_MS;
        if (userBusy) staStateAt = now - STA_RETRY_MS + 30000;  // look again in 30 s
        else staBegin();
      }
      break;
    default:
      break;
  }
}

// LAN (redesign 2026-12-14): DHCP first; no lease in 30 s = static 192.168.50.50, and
// from there DHCP is asked again every 2 minutes (the old code stayed static for good
// while the cable stayed in, which is how the tank got lost on 192.168.50.50).
// ETH.begin failures back off 5 s instead of retrying on every loop pass.
static uint32_t ethBeginTry = 0;
static uint32_t staticSince = 0;
static bool dhcpProbe = false;
static const uint32_t DHCP_FIRST_MS = 30000;
static const uint32_t DHCP_PROBE_MS = 15000;
static const uint32_t DHCP_RETRY_MS = 120000;

static void serviceEth() {
  if (cfg.mode != MODE_LAN) return;
  const uint32_t now = millis();
  if (!ethStarted) {
    if (now < 1500) return;
    if (ethBeginTry && now - ethBeginTry < 5000) return;
    ethBeginTry = now;
    ETH.setPollPeriod(10);
    if (!ETH.begin(ETH_PHY_W5500, 1, PIN_ETH_CS, -1, PIN_ETH_RST, SPI2_HOST, PIN_ETH_SCK, PIN_ETH_MISO, PIN_ETH_MOSI, 20)) {
      LOGLN("LAN hardware failed, retry in 5 s");
      return;
    }
    ethStarted = true;
    dhcpStart = now;
    LOGLN("LAN DHCP");
  }
  if (!ETH.linkUp()) {
    if (ethStatic) {
      ETH.config(IPAddress((uint32_t)0), IPAddress((uint32_t)0), IPAddress((uint32_t)0));
      ethStatic = false;
    }
    dhcpProbe = false;
    noteLanIp(IPAddress((uint32_t)0));
    dhcpStart = now;
    return;
  }
  IPAddress ip = ETH.localIP();
  if (!ethStatic) {
    if (ip[0]) {
      if (dhcpProbe) LOGLN("LAN: DHCP lease again, static fallback left");
      dhcpProbe = false;
      noteLanIp(ip);
      return;
    }
    noteLanIp(IPAddress((uint32_t)0));
    if (now - dhcpStart >= (dhcpProbe ? DHCP_PROBE_MS : DHCP_FIRST_MS)) {
      if (ETH.config(FALLBACK_TANK_IP, FALLBACK_GATEWAY, FALLBACK_SUBNET, FALLBACK_DNS)) {
        ethStatic = true;
        staticSince = now;
        dhcpProbe = false;
        LOGLN("LAN static 192.168.50.50 (DHCP again in 2 min)");
        noteLanIp(ETH.localIP());
      } else {
        dhcpStart = now;
      }
    }
    return;
  }
  noteLanIp(ip);
  if (now - staticSince >= DHCP_RETRY_MS) {
    LOGLN("LAN: asking DHCP again");
    ETH.config(IPAddress((uint32_t)0), IPAddress((uint32_t)0), IPAddress((uint32_t)0));
    ethStatic = false;
    dhcpProbe = true;
    dhcpStart = now;
  }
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

// Top of the tank (redesign): 95% is 23.5 cm from the sensor, inside the JSN-SR04T's
// blind zone (about 25 cm, datasheet). The float level sensor (lvl) is the guaranteed
// path to the alarm. In addition a level that was FOLLOWED continuously up to the
// sensor's near limit (SENSOR_MIN_CM) is reported as at least the alarm %, until it
// goes back below TOP_RELEASE_CM. A level reached by a jump never counts.
static bool topLatched = false;

static float reportedPercent() {
  if (levelWet) return 100.0f;
  float p = distanceToPercent(smoothCm);
  if (!isnan(p) && topLatched && p < (float)cfg.critPct) p = (float)cfg.critPct;
  return p;
}

static bool reportedOk() {
  if (levelWet) return true;
  return readingStable && !isnan(smoothCm);
}

// ---- fix6 robustness: OTA headroom, health check + rollback, watchdogs ----
// The bootloader (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y in the core's sdkconfig)
// boots a freshly OTA-written image as PENDING_VERIFY. The Arduino core would mark
// it valid at once; verifyRollbackLater() = true stops that, and serviceHealth()
// marks it valid only after HEALTH_OK_MS of: network up, HTTP answering, heap OK.
// Not healthy within HEALTH_DEADLINE_MS, or a reboot/crash before that: the
// bootloader goes back to the previous image.
static const uint32_t HEALTH_OK_MS = 60000;
static const uint32_t HEALTH_DEADLINE_MS = 300000;
static const uint32_t HEALTH_FREE_MIN = 40000;   // bytes free heap
static const uint32_t HEALTH_BLOCK_MIN = 20000;  // bytes largest free block
// Low-heap watchdog: largest block or free heap under these for LOWHEAP_MS = clean reboot.
static const uint32_t LOWHEAP_BLOCK = 12000;
static const uint32_t LOWHEAP_FREE = 24000;
static const uint32_t LOWHEAP_MS = 120000;
// loop() not running for this long (outside an OTA upload) = restart.
static const uint32_t LOOP_STALL_MS = 60000;
// HTTP self-test (GET / over 127.0.0.1): restart after this many failures in a row,
// once it has worked at least once since boot. 60 s apart (10 s while pending).
static const uint8_t SELFTEST_FAIL_REBOOT = 5;
// OTA start with less than this largest block: release Bluetooth memory first.
static const uint32_t OTA_BLE_RELEASE_BLOCK = 24000;

static volatile bool otaActive = false;
static volatile uint32_t loopBeat = 0;
static volatile uint32_t selfOkAt = 0;
static volatile uint32_t selfOkCount = 0;
static volatile uint8_t selfFails = 0;
static volatile uint32_t selfLastBytes = 0;
static volatile uint32_t selfLastMs = 0;
static volatile uint32_t httpOkAt = 0;   // last /api/status answered (browser polls it)
static bool pendingVerify = false;
static bool appValidated = false;
static bool bleReleased = false;
static uint32_t healthySince = 0;
static const char* bootSlot = "?";

static volatile uint8_t labMode = 0;  // fix7 lab state, the rest is in the lab block below
static uint32_t labSeq = 0, labStartSeq = 0;

static uint32_t udpSeq = 0;
static bool trialBoot = false;           // software rollback guard, see bootGuard()
static uint8_t guardBoots = 0;
static const char* otaStateName = "?";   // bootloader's view of the running image

// Real MACs (redesign): "lan" = the W5500/ETH MAC, "wifi" = the chip's station MAC.
static void realMacs(char lan[13], char wifi[13]) {
  uint8_t e[6] = {0}, w[6] = {0};
  if (ethStarted) ETH.macAddress(e);
  else esp_read_mac(e, ESP_MAC_ETH);
  esp_read_mac(w, ESP_MAC_WIFI_STA);
  macToHex(e, lan);
  macToHex(w, wifi);
}

static String statusJson() {
  chosenIps();
  const float cm = smoothCm;
  const float pct = reportedPercent();
  char lan[13], wifi[13];
  realMacs(lan, wifi);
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
  s += ",\"fault\":";
  s += sensorFault ? "1" : "0";
  s += ",\"top\":";
  s += topLatched ? "1" : "0";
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
  s += ",\"cr\":";
  s += String((unsigned)cfg.critPct);
  s += ",\"rb\":";
  s += String((unsigned)cfg.resetPct);
  s += ",\"fw\":\"" FW_VERSION "\"";
  s += ",\"mac\":\"";
  s += lan;
  s += "\",\"lan\":\"";
  s += lan;
  s += "\",\"wifi\":\"";
  s += wifi;
  s += "\"";
  s += ",\"heap\":" + String((unsigned long)ESP.getFreeHeap());
  s += ",\"heap_max\":" + String((unsigned long)ESP.getMaxAllocHeap());
  s += ",\"min_free\":" + String((unsigned long)ESP.getMinFreeHeap());
  s += ",\"up_s\":" + String((unsigned long)(millis() / 1000));
  s += ",\"slot\":\"";
  s += bootSlot;
  s += "\",\"app\":\"";
  s += (pendingVerify || trialBoot) ? "pending" : "valid";
  s += "\",\"ota\":\"";
  s += otaStateName;
  s += "\",\"trial\":";
  s += trialBoot ? "1" : "0";
  s += ",\"boots\":" + String((unsigned)guardBoots);
  s += ",\"selftest\":" + String((unsigned long)selfOkCount);
  s += ",\"selftest_fail\":" + String((unsigned)selfFails);
  if (labMode) s += ",\"lab\":" + String((unsigned)labMode) + ",\"lab_n\":" + String((unsigned long)(labSeq - labStartSeq));
  s += ",\"near_pct\":";
  s += String((unsigned)lastNearPct);
  s += ",\"valid_pct\":";
  s += String((unsigned)lastValidPct);
  s += ",\"clusters\":" + String(tracker.clusters());
  s += ",\"jumps\":" + String((unsigned long)tracker.jumps());
  s += ",\"pings\":" + String((unsigned long)pingCount);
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

// Calibration (redesign): no blocking batches any more. It uses the tracker's current
// level, which must be valid and steady, and refuses anything implausible.
static bool calibrateFrom(float emptyCm, float fullCm, float nowPct, char* err, size_t errN) {
  if (!tankGeometryOk(emptyCm, fullCm, err, errN)) return false;
  if (!(nowPct >= 0 && nowPct <= 90)) {
    snprintf(err, errN, "Current level must be 0 to 90%% (the top is in the sensor blind zone)");
    return false;
  }
  if (levelWet) {
    snprintf(err, errN, "Level sensor is wet: calibrate when the water is lower");
    return false;
  }
  const uint32_t now = millis();
  if (!tracker.valid() || sensorFault || !tracker.stable(now)) {
    snprintf(err, errN, "No steady echo right now. Wait for 'steady' and try again");
    return false;
  }
  const float measured = tracker.levelRaw();
  const float span = emptyCm - fullCm;
  const float expected = emptyCm - (nowPct / 100.0f) * span;
  const float offset = measured - expected;
  if (fabsf(offset) > 10.0f) {
    snprintf(err, errN, "Echo %.1f cm is %.1f cm from %d%%: more than 10 cm, refused", measured, offset, (int)(nowPct + 0.5f));
    return false;
  }
  const float newEmpty = emptyCm + offset;
  const float newFull = fullCm + offset;
  if (!tankGeometryOk(newEmpty, newFull, err, errN)) return false;
  cfg.emptyCm = newEmpty;
  cfg.fullCm = newFull;
  trimCm = 0;
  saveCfg(cfg);
  saveTrim();
  snprintf(err, errN, "Echo %.1f cm is %d%%. Empty %.1f, full %.1f, span %.1f cm", measured, (int)(nowPct + 0.5f),
           newEmpty, newFull, span);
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

// ---- fix6: rollback hooks, health, watchdogs, light pages ----
// Tell the Arduino core not to mark a PENDING_VERIFY image valid at start-up.
extern "C" bool verifyRollbackLater() { return true; }

static void readAppState() {
  const esp_partition_t* run = esp_ota_get_running_partition();
  if (run) bootSlot = run->label;
  esp_ota_img_states_t st;
  if (run && esp_ota_get_state_partition(run, &st) == ESP_OK) {
    otaStateName = st == ESP_OTA_IMG_PENDING_VERIFY ? "pending_verify"
                   : st == ESP_OTA_IMG_VALID        ? "valid"
                   : st == ESP_OTA_IMG_NEW          ? "new"
                   : st == ESP_OTA_IMG_UNDEFINED    ? "undefined"
                   : st == ESP_OTA_IMG_INVALID      ? "invalid"
                                                    : "aborted";
    if (st == ESP_OTA_IMG_PENDING_VERIFY) pendingVerify = true;
  } else {
    otaStateName = "unknown";
  }
  LOG("app %s: bootloader state %s%s\n", bootSlot, otaStateName,
      pendingVerify ? " (bootloader rollback armed)" : "");
}

// Software rollback guard (redesign 2026-12-14). Works even when the bootloader on the
// board has no rollback support (or the uploader did not mark the image NEW):
// an image is "on trial" until it has been healthy for HEALTH_OK_MS once; then its
// version goes to NVS "boot"/"goodfw". Every boot on trial is counted. More than
// GUARD_MAX_BOOTS boots on trial (crash loop, watchdog loop), or not healthy within
// HEALTH_DEADLINE_MS: the other OTA slot (the previous firmware) is selected and the
// board restarts into it.
static const uint8_t GUARD_MAX_BOOTS = 4;

static bool bootOtherSlot(const char* why) {
  const esp_partition_t* run = esp_ota_get_running_partition();
  const esp_partition_t* other = esp_ota_get_next_update_partition(nullptr);
  esp_app_desc_t d;
  if (!other || other == run || esp_ota_get_partition_description(other, &d) != ESP_OK) {
    LOG("rollback (%s): no valid image in the other slot\n", why);
    return false;
  }
  LOG("rollback (%s): booting %s (%s)\n", why, other->label, d.version);
  Preferences p;
  if (p.begin("boot", false)) {
    p.putUChar("tries", 0);
    p.putString("rolled", FW_VERSION);
    p.end();
  }
  if (esp_ota_set_boot_partition(other) != ESP_OK) {
    LOGLN("rollback: set boot partition failed");
    return false;
  }
  delay(100);
  esp_restart();
  return true;
}

static void bootGuard() {
  Preferences p;
  if (!p.begin("boot", false)) return;
  String good = p.getString("goodfw", "");
  uint8_t tries = p.getUChar("tries", 0);
  trialBoot = good != FW_VERSION;
  if (!trialBoot) {
    if (tries) p.putUChar("tries", 0);
    p.end();
    return;
  }
  if (tries < 255) tries++;
  p.putUChar("tries", tries);
  p.end();
  guardBoots = tries;
  LOG("boot guard: %s on trial, boot %u of %u\n", FW_VERSION, (unsigned)tries, (unsigned)GUARD_MAX_BOOTS);
  if (tries > GUARD_MAX_BOOTS) bootOtherSlot("too many boots on trial");
}

static bool netUp() {
  if (cfg.mode == MODE_LAN) return ethIp[0] != 0;
  if (cfg.mode == MODE_WIFI) return WiFi.status() == WL_CONNECTED;
  return true;  // hotspot / setup mode
}

static uint32_t lastPingAt = 0;  // sensor loop heartbeat
static uint32_t lastEchoAt = 0;  // last ping with any echo (health: the sensor answers)

static bool healthNow(uint32_t now) {
  const bool httpOk = (selfOkAt && now - selfOkAt < 30000) || (httpOkAt && now - httpOkAt < 30000);
  const bool sensorLoop = labMode || (lastPingAt && now - lastPingAt < 5000 && lastEchoAt && now - lastEchoAt < 30000);
  return netUp() && httpOk && sensorLoop && ESP.getFreeHeap() >= HEALTH_FREE_MIN &&
         ESP.getMaxAllocHeap() >= HEALTH_BLOCK_MIN;
}

static void markAppValid(const char* why) {
  if (!pendingVerify && !trialBoot) return;
  if (pendingVerify && esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
    pendingVerify = false;
    appValidated = true;
    otaStateName = "valid";
  }
  if (trialBoot) {
    Preferences p;
    if (p.begin("boot", false)) {
      p.putString("goodfw", FW_VERSION);
      p.putUChar("tries", 0);
      p.end();
    }
    trialBoot = false;
  }
  LOG("app %s confirmed (%s)\n", bootSlot, why);
}

// Called every loop(): health check for an image on trial + low-heap watchdog.
static void serviceHealth(uint32_t now) {
  static uint32_t last = 0;
  static uint32_t lowSince = 0;
  static bool rollbackTried = false;
  loopBeat = now;
  if (now - last < 1000) return;
  last = now;
  if (otaActive) return;
  if (pendingVerify || trialBoot) {
    if (healthNow(now)) {
      if (!healthySince) healthySince = now;
      if (now - healthySince >= HEALTH_OK_MS) markAppValid("healthy 60 s: network, HTTP, sensor loop, heap");
    } else {
      healthySince = 0;
    }
    if ((pendingVerify || trialBoot) && now >= HEALTH_DEADLINE_MS && !rollbackTried) {
      rollbackTried = true;
      LOG("app %s not healthy in %lu s: rollback to the previous image\n", bootSlot,
          (unsigned long)(HEALTH_DEADLINE_MS / 1000));
      delay(100);
      if (pendingVerify) esp_ota_mark_app_invalid_rollback_and_reboot();
      bootOtherSlot("not healthy in time");
    }
  }
  const uint32_t freeH = ESP.getFreeHeap();
  const uint32_t block = ESP.getMaxAllocHeap();
  if (block < LOWHEAP_BLOCK || freeH < LOWHEAP_FREE) {
    if (!lowSince) {
      lowSince = now;
      LOG("low heap: free %lu block %lu\n", (unsigned long)freeH, (unsigned long)block);
    }
    if (now - lowSince >= LOWHEAP_MS && !rebootAt) {
      LOG("low heap for %lu s: reboot\n", (unsigned long)(LOWHEAP_MS / 1000));
      armReboot();
    }
  } else {
    lowSince = 0;
  }
}

// One GET / over loopback, HTTP/1.0 so the server streams and closes.
static bool httpSelfTest() {
  WiFiClient c;
  const uint32_t t0 = millis();
  if (!c.connect(IPAddress(127, 0, 0, 1), HTTP_PORT, 3000)) return false;
  c.print("GET / HTTP/1.0\r\nHost: self\r\nUser-Agent: selftest\r\n\r\n");
  char head[13] = {0};
  uint8_t hn = 0;
  uint32_t bytes = 0;
  uint8_t buf[256];
  while (millis() - t0 < 10000) {
    const int a = c.available();
    if (a > 0) {
      const int r = c.read(buf, a > (int)sizeof(buf) ? sizeof(buf) : a);
      for (int i = 0; i < r && hn < 12; i++) head[hn++] = (char)buf[i];
      if (r > 0) bytes += r;
    } else if (!c.connected()) {
      break;
    } else {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
  c.stop();
  selfLastBytes = bytes;
  selfLastMs = millis() - t0;
  return !strncmp(head, "HTTP/1.", 7) && strstr(head, " 200") && bytes > 2000;
}

// Separate task: HTTP self-test and the loop-stall watchdog. It does not depend
// on loop() running, so it also catches a hung loop.
static void healthTask(void*) {
  vTaskDelay(pdMS_TO_TICKS(15000));  // let the network and server come up
  uint32_t nextTest = 0;
  for (;;) {
    const uint32_t now = millis();
    if (!otaActive && loopBeat && now - loopBeat > LOOP_STALL_MS) {
      LOG("loop stalled %lu s: restart\n", (unsigned long)((now - loopBeat) / 1000));
      delay(100);
      esp_restart();
    }
    if (!otaActive && !rebootAt && (int32_t)(now - nextTest) >= 0) {
      if (httpSelfTest()) {
        selfOkAt = millis();
        selfOkCount = selfOkCount + 1;
        selfFails = 0;
      } else {
        if (selfFails < 255) selfFails = selfFails + 1;
        LOG("http self-test failed (%u in a row, %lu bytes, %lu ms)\n", (unsigned)selfFails,
            (unsigned long)selfLastBytes, (unsigned long)selfLastMs);
        if (selfOkCount && selfFails >= SELFTEST_FAIL_REBOOT && !otaActive) {
          LOGLN("web server not answering: restart");
          delay(100);
          esp_restart();
        }
      }
      nextTest = millis() + (pendingVerify ? 10000 : 60000);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// Streams any page in 1 KB chunks instead of one big String.
struct ChunkOut {
  static char buf[1024];
  size_t n = 0;
  void add(const char* p, size_t l) {
    while (l) {
      size_t k = sizeof(buf) - n;
      if (k > l) k = l;
      memcpy(buf + n, p, k);
      n += k;
      p += k;
      l -= k;
      if (n == sizeof(buf)) flush();
    }
  }
  void flush() {
    if (n) server.sendContent(buf, n);
    n = 0;
  }
  ChunkOut& operator+=(const char* p) { add(p, strlen(p)); return *this; }
  ChunkOut& operator+=(const String& x) { add(x.c_str(), x.length()); return *this; }
  ChunkOut& operator+=(char c) { add(&c, 1); return *this; }
  ChunkOut& operator+=(unsigned char v) { return *this += String((unsigned)v); }  // number, like String
  ChunkOut& operator+=(int v) { return *this += String(v); }
  ChunkOut& operator+=(unsigned int v) { return *this += String(v); }
  ChunkOut& operator+=(long v) { return *this += String(v); }
  ChunkOut& operator+=(unsigned long v) { return *this += String(v); }
  ChunkOut& operator+=(float v) { return *this += String(v, 2); }
};
char ChunkOut::buf[1024];

static void sendPortal(int code, const char* msg) {
  lastHit = millis();
  chosenIps();
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(code, "text/html", "");
  ChunkOut out;
  portalPageTo(out, true, cfg, ipBuf, modeIpBuf, msg ? msg : "");
  out.flush();
  server.sendContent("");
}

// Tiny recovery page: static, from flash, no heap. Upload + reboot only.
static const char RECOVERY_HTML[] PROGMEM =
    "<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>Tank recovery</title></head><body><h3>Tank recovery</h3><pre id=st>...</pre>"
    "<input id=f type=file accept=.bin> <button onclick=up()>Flash</button> <span id=m></span><br><br>"
    "<button onclick=\"fetch('/reboot',{method:'POST'}).then(()=>m.textContent='Rebooting')\">Reboot</button>"
    " <a href=/>Full page</a><script>"
    "fetch('/api/status').then(r=>r.json()).then(j=>st.textContent='fw '+j.fw+'\\nslot '+j.slot+' '+j.app+"
    "'\\nheap '+j.heap+' max '+j.heap_max+' min '+j.min_free+'\\nup '+j.up_s+' s').catch(e=>{});"
    "function up(){if(!f.files[0]){m.textContent='Choose the .bin';return;}let x=new XMLHttpRequest();"
    "x.open('POST','/update');x.upload.onprogress=e=>{if(e.lengthComputable)m.textContent=Math.round(100*e.loaded/e.total)+'%'};"
    "x.onload=()=>m.textContent=x.status==200?'Flashed. Rebooting.':'Failed: '+x.responseText;"
    "x.onerror=()=>m.textContent='Link dropped';let b=new FormData();b.append('firmware',f.files[0]);x.send(b);}"
    "</script></body></html>";

static void handleRecovery() {
  server.send_P(200, "text/html", RECOVERY_HTML);
}

// POST /reboot: restart only, no setting changes.
static void handleReboot() {
  server.send(200, "text/plain", "rebooting");
  LOGLN("reboot requested over HTTP");
  armReboot();
}

// ---------------------------------------------------------------------------
// fix8 lab: echo lab with live knobs (web page GET /lab). Normal ranging at every boot,
// unless Ajay explicitly saved the lab params with "start lab after reboot".
// Physics: the JSN-SR04T answers each trigger with ONE high pulse whose width is the time
// to the first echo its own receiver accepts (it has its own blanking/ring-down logic inside).
// Knobs that can change what it reports: ping gap (late echoes of the previous ping /
// transducer still ringing), trigger width, idle before a ping, temperature read timing
// (bus/CPU noise right before the ping). Knobs that only change how WE look at it:
// listen window, blanking, capture mode, batch size, filter.
// There is no sensor power GPIO: JSN VCC comes from the ESP32-S3 5V pin (config.h,
// docs/connections.md), so a power-cycle knob is not possible in firmware.
// Engine: non-blocking state machine in loop(); a GPIO interrupt time-stamps the ECHO edges
// (esp_timer). Blocking per ping = trigger width (<= 1 ms); only the "pulseIn" capture mode
// blocks up to 40 ms (same as the old firmware). Static RAM only, no heap use.
// Safety: auto-stop on heap_max < 40 KB or free < 60 KB, on OTA, at the time limit
// (1-120 min). While it runs the display shows "--" + fault because ranging is paused.
#ifndef LAB_RING
#define LAB_RING 236  // fix9: 4 fewer (128 B) pays for the strategy stage, static RAM stays at fix8 level
#endif
#ifndef LAB_PINGS
#define LAB_PINGS 60
#endif
#ifndef LAB_MAX_MIN
#define LAB_MAX_MIN 15
#endif
static const uint32_t LAB_HEAP_MAX_MIN = 40000;
static const uint32_t LAB_HEAP_FREE_MIN = 60000;
static const uint32_t LAB_PULSEIN_CAP_US = 40000;
enum { LT_NONE = 0, LT_BEFORE = 1, LT_AT = 2, LT_PAUSE = 3 };
enum { LCAP_FIRST = 0, LCAP_ALL = 1, LCAP_PULSEIN = 2 };
enum { LF_RAW = 0, LF_MEDIAN = 1, LF_MODE = 2 };
static const uint8_t LAB_PARAM_VER = 2;  // fix9: strategy fields added
struct LabParams {
  uint16_t gapMs;        // 0 = as soon as the echo is over, else 18..2000
  uint16_t trigUs;       // 10..1000
  uint32_t winUs;        // listen window 2000..120000 (pulseIn timeout = min(win, 40000))
  uint16_t tempOffMs;    // LT_AT: ms after the trigger, 0..1000
  uint16_t tempEveryMs;  // 100..10000
  uint16_t idleMs;       // 0..10000 silence before each batch
  uint16_t stepPings;    // 20..500 pings per preset step
  uint16_t minutes;      // 1..120
  uint8_t blankCm;       // 0..100: ignore pulses shorter than this
  uint8_t batchN;        // 1..50
  uint8_t filt;          // LF_*
  uint8_t tempPos;       // LT_*
  uint8_t capture;       // LCAP_*
  uint8_t preset;        // 0 manual, 1 gap sweep, 2 temperature policy, 3 first ping after idle
  uint8_t ver;
  // fix9 strategy knobs (only change how readings are judged, except pull = ECHO input mode)
  uint8_t strat;         // LS_*
  uint8_t pull;          // 0 INPUT, 1 INPUT_PULLUP, 2 INPUT_PULLDOWN (lab only, INPUT again at stop)
  uint8_t minCm;         // 0..250: per-ping reading below this = rejected "too close"
  uint8_t maxCm;         // 1..250: per-ping reading above this = rejected "too far"
  uint8_t kValid;        // LS_KVALID: valid pings needed in a batch (1..50)
  uint8_t tolCm;         // LS_AGREE / LS_JUMP: agreement tolerance 1..50 cm
  uint8_t emaPct;        // LS_EMA: alpha 1..100 %
  uint8_t jumpCm;        // LS_JUMP: max jump 1..100 cm
};
enum { LS_NONE = 0, LS_NEWPING = 1, LS_KVALID = 2, LS_AGREE = 3, LS_EMA = 4, LS_JUMP = 5, LS_KALMAN = 6 };
static LabParams labP;
static void labDefaults(LabParams& p) {
  p.gapMs = 80; p.trigUs = 20; p.winUs = 30000; p.tempOffMs = 30; p.tempEveryMs = 2000; p.idleMs = 0;
  p.stepPings = LAB_PINGS; p.minutes = LAB_MAX_MIN; p.blankCm = 0; p.batchN = 5; p.filt = LF_MEDIAN;
  p.tempPos = LT_NONE; p.capture = LCAP_ALL; p.preset = 0; p.ver = LAB_PARAM_VER;
  p.strat = LS_NONE; p.pull = 0; p.minCm = 0; p.maxCm = 250; p.kValid = 3; p.tolCm = 2; p.emaPct = 30; p.jumpCm = 10;
}
static long labClampL(long v, long lo, long hi) { return v < lo ? lo : v > hi ? hi : v; }
static void labClamp(LabParams& p) {
  if (p.gapMs != 0) p.gapMs = (uint16_t)labClampL(p.gapMs, 18, 2000);
  p.trigUs = (uint16_t)labClampL(p.trigUs, 10, 1000);
  p.winUs = (uint32_t)labClampL((long)p.winUs, 2000, 120000);
  p.tempOffMs = (uint16_t)labClampL(p.tempOffMs, 0, 1000);
  p.tempEveryMs = (uint16_t)labClampL(p.tempEveryMs, 100, 10000);
  p.idleMs = (uint16_t)labClampL(p.idleMs, 0, 10000);
  p.stepPings = (uint16_t)labClampL(p.stepPings, 20, 500);
  p.minutes = (uint16_t)labClampL(p.minutes, 1, 120);
  p.blankCm = (uint8_t)labClampL(p.blankCm, 0, 100);
  p.batchN = (uint8_t)labClampL(p.batchN, 1, 50);
  if (p.filt > LF_MODE) p.filt = LF_MEDIAN;
  if (p.tempPos > LT_PAUSE) p.tempPos = LT_NONE;
  if (p.capture > LCAP_PULSEIN) p.capture = LCAP_ALL;
  if (p.preset > 3) p.preset = 0;
  if (p.strat > LS_KALMAN) p.strat = LS_NONE;
  if (p.pull > 2) p.pull = 0;
  p.minCm = (uint8_t)labClampL(p.minCm, 0, 250);
  p.maxCm = (uint8_t)labClampL(p.maxCm, 1, 250);
  p.kValid = (uint8_t)labClampL(p.kValid, 1, 50);
  p.tolCm = (uint8_t)labClampL(p.tolCm, 1, 50);
  p.emaPct = (uint8_t)labClampL(p.emaPct, 1, 100);
  p.jumpCm = (uint8_t)labClampL(p.jumpCm, 1, 100);
  p.ver = LAB_PARAM_VER;
}
// NVS namespace "lab" only (never "cfg"): key "p" = LabParams, "auto" = start at boot.
static bool labHasSaved = false, labAuto = false;
static void labLoadSaved() {
  labDefaults(labP);
  Preferences pr;
  if (!pr.begin("lab", true)) return;  // namespace missing = never saved
  LabParams t;
  if (pr.getBytesLength("p") == sizeof(t) && pr.getBytes("p", &t, sizeof(t)) == sizeof(t) && t.ver == LAB_PARAM_VER) {
    labClamp(t);
    labP = t;
    labHasSaved = true;
    labAuto = pr.getUChar("auto", 0) != 0;
  }
  pr.end();
}
static bool labSaveParams(bool autoStart) {
  Preferences pr;
  if (!pr.begin("lab", false)) return false;
  const bool ok = pr.putBytes("p", &labP, sizeof(labP)) == sizeof(labP) && pr.putUChar("auto", autoStart ? 1 : 0) == 1;
  pr.end();
  if (ok) { labHasSaved = true; labAuto = autoStart; }
  return ok;
}
static bool labClearSaved() {
  Preferences pr;
  if (!pr.begin("lab", false)) return false;
  const bool ok = pr.clear();  // clears only the "lab" namespace
  pr.end();
  labHasSaved = false;
  labAuto = false;
  labDefaults(labP);
  return ok;
}

struct LabStep {
  uint16_t gapMs;
  uint8_t temp;
  uint8_t burst;     // 0 = no bursts; else pings per burst, then idleMs of silence
  uint16_t idleMs;
  uint8_t mult;      // pings = stepPings * mult
  const char* name;
};
static const LabStep LAB1[] = {{0, LT_NONE, 0, 0, 1, "min"},   {25, LT_NONE, 0, 0, 1, "25"},   {40, LT_NONE, 0, 0, 1, "40"},
                               {60, LT_NONE, 0, 0, 1, "60"},   {80, LT_NONE, 0, 0, 1, "80"},   {100, LT_NONE, 0, 0, 1, "100"},
                               {200, LT_NONE, 0, 0, 1, "200"}, {500, LT_NONE, 0, 0, 1, "500"}};
static const LabStep LAB2[] = {{80, LT_NONE, 0, 0, 5, "80_notemp"},
                               {80, LT_BEFORE, 0, 0, 5, "80_before"},
                               {80, LT_AT, 0, 0, 5, "80_at_offset"},
                               {80, LT_PAUSE, 0, 0, 5, "80_pause10"},
                               {200, LT_BEFORE, 0, 0, 2, "200_before"}};
static const LabStep LAB3[] = {{80, LT_NONE, 6, 1000, 1, "idle1s"}, {80, LT_NONE, 6, 2000, 1, "idle2s"}, {80, LT_NONE, 6, 5000, 1, "idle5s"}};
static LabStep labManual = {80, LT_NONE, 0, 0, 1, "manual"};
static const uint8_t LAB_FLAG_TEMP_BEFORE = 1;  // a temperature read ended right before this trigger
static const uint8_t LAB_FLAG_TEMP_IN = 2;      // a temperature read ran inside this ping's window
static const uint8_t LAB_FLAG_AFTER_IDLE = 4;   // first ping after an idle silence
static const uint8_t LAB_FLAG_ISR_MORE = 8;     // more than 8 edges (only the first 8 kept)
static const uint8_t LAB_FLAG_NOECHO_WIN = 16;  // waited the full window, no edge at all
static const uint8_t LAB_FLAG_PRE_FALL = 32;    // first edge was a fall (ECHO was high before)
static const uint8_t LAB_FLAG_TEMP_GAP = 64;    // a temperature read ran in the gap before this ping
static const uint8_t LAB_FLAG_STEP_FIRST = 128; // first ping of a step/apply: gap not representative
static const uint16_t LAB_NONE = 0xFFFF;
struct LabRec {            // 32 bytes
  uint32_t seq;
  uint32_t gapUs;          // trigger to previous trigger
  uint16_t rise[3], fall[3];  // us after TRIG fell, LAB_NONE = none
  uint16_t sinceTemp;      // 0.1 ms since the last temperature read ended (0xFFFF = never / > 6.5 s)
  uint16_t tempUs;         // duration of the read that ended right before this trigger
  uint16_t readCm10;       // the reading after capture mode + blanking, 0.1 cm, LAB_NONE = none
  uint16_t trigUs;
  uint8_t step, flags, edges, pre;
};
struct LabStat {
  uint32_t n, multi, tN, gapN;
  uint64_t gapSum;
  uint32_t hist[7];        // reading: <20, 20-25, 25-33, 33-45, 45-100, >=100 cm, none
  uint32_t tHist[7];       // same, only pings < 100 ms after a temperature read
};
static LabRec labRing[LAB_RING];
static LabStat labStats[8];
static uint32_t labH[25];        // live: 5 cm bins 0..120 cm, [24] = none
static uint32_t labPc[4];        // live: pulses per ping 0 / 1 / 2 / 3+
static uint16_t labBatchRing[10];  // last batch results, 0.1 cm, LAB_NONE = none
static uint8_t labBatchHead = 0, labBatchCount = 0;
static float labBatchVals[50];
static uint8_t labBatchValN = 0, labBatchPings = 0;
// fix9 strategy stage: counters + last 10 outputs (all static, ~120 B)
struct LabStrat {
  uint32_t pn, p22, p27, close, far, noecho;  // per ping: total, 21-24 cm, 26-28 cm, gate rejects, no echo
  uint32_t batches, out, fail, o22, o27;       // per batch output
  uint32_t oh[7];                              // output buckets like hist
  float prev, acc, ema, kx, kp, pend;          // filter state, NAN = empty
  uint8_t pendN;
};
static LabStrat labS;
static uint16_t labSRing[10];
static uint8_t labSHead = 0, labSCount = 0;
static int labBucketCm(float cm) {
  if (isnan(cm)) return 6;
  if (cm < 20) return 0;
  if (cm < 25) return 1;
  if (cm < 33) return 2;
  if (cm < 45) return 3;
  if (cm < 100) return 4;
  return 5;
}
static void labStratReset() {
  memset(&labS, 0, sizeof(labS));
  labS.prev = labS.acc = labS.ema = labS.kx = labS.pend = NAN;
  labS.kp = 25.0f;
  labSHead = labSCount = 0;
}
// One batch is closed: v = the batch value after the fix8 filter, nValid = valid pings in it.
static void labStratOut(float v, uint8_t nValid) {
  labS.batches++;
  float o = NAN;
  const float tol = labP.tolCm;
  switch (labP.strat) {
    case LS_NONE: o = v; break;
    case LS_NEWPING: o = v; break;  // median of the valid pings (filter forced to median)
    case LS_KVALID: o = nValid >= labP.kValid ? v : NAN; break;
    case LS_AGREE:
      if (!isnan(v) && !isnan(labS.prev) && fabsf(v - labS.prev) <= tol) o = v;
      labS.prev = v;
      break;
    case LS_EMA:
      if (!isnan(v)) labS.ema = isnan(labS.ema) ? v : labS.ema + (labP.emaPct / 100.0f) * (v - labS.ema);
      o = labS.ema;
      break;
    case LS_JUMP:
      if (isnan(v)) { o = labS.acc; break; }
      if (isnan(labS.acc) || fabsf(v - labS.acc) <= labP.jumpCm) { labS.acc = v; labS.pendN = 0; o = v; break; }
      // a jump: accept the new level only after 3 batches that agree with each other
      if (labS.pendN && fabsf(v - labS.pend) <= tol) labS.pendN++; else { labS.pend = v; labS.pendN = 1; }
      if (labS.pendN >= 3) { labS.acc = v; labS.pendN = 0; o = v; } else o = NAN;
      break;
    case LS_KALMAN:
      if (!isnan(v)) {
        if (isnan(labS.kx)) { labS.kx = v; labS.kp = 4.0f; }
        else {
          labS.kp += 0.05f;                       // process noise (cm^2 per batch)
          const float k = labS.kp / (labS.kp + 4.0f);  // measurement noise 4 cm^2 (2 cm sd)
          labS.kx += k * (v - labS.kx);
          labS.kp *= (1 - k);
        }
      }
      o = labS.kx;
      break;
  }
  if (isnan(o)) labS.fail++;
  else {
    labS.out++;
    if (o >= 21 && o < 24) labS.o22++;
    if (o >= 26 && o <= 28) labS.o27++;
  }
  labS.oh[labBucketCm(o)]++;
  labSRing[labSHead] = isnan(o) ? 0xFFFF : (uint16_t)(o * 10 + 0.5f);
  labSHead = (uint8_t)((labSHead + 1) % 10);
  if (labSCount < 10) labSCount++;
}
static uint8_t labRun = 0;
static uint8_t labStep = 0;
static uint16_t labInStep = 0;
static uint8_t labBurstCnt = 0;
static uint32_t labDeadline = 0;
static const char* labReason = "never started";
static volatile bool labArmed = false;
static volatile bool labFirstOnly = false;
static volatile bool labSeenRise = false;
static volatile uint8_t labEdgeN = 0;
static volatile uint8_t labEdgeLv = 0;
static volatile uint32_t labEdgeT[8];
static volatile uint32_t labLastEdge = 0;
static volatile uint8_t labLastLv = 0;
static bool labPend = false;
static uint32_t labTrigUs = 0, labFallUs = 0, labNextUs = 0, labLastTrigUs = 0, labPulseInUs = 0;
static uint32_t labLastTempEnd = 0, labLastTempMs = 0;
static bool labTempEver = false, labAtDone = false, labPauseWait = false, labIdleNext = false, labStepNew = true;
static uint8_t labPendFlags = 0, labPre = 0, labGapFlags = 0;
static uint16_t labPendTempUs = 0;
static uint32_t labStepGapUs = 0;

static const LabStep* labSteps(uint8_t preset, int* n) {
  if (preset == 1) { *n = sizeof(LAB1) / sizeof(LAB1[0]); return LAB1; }
  if (preset == 2) { *n = sizeof(LAB2) / sizeof(LAB2[0]); return LAB2; }
  if (preset == 3) { *n = sizeof(LAB3) / sizeof(LAB3[0]); return LAB3; }
  labManual.gapMs = labP.gapMs;
  labManual.temp = labP.tempPos;
  labManual.burst = labP.idleMs ? labP.batchN : 0;
  labManual.idleMs = labP.idleMs;
  *n = 1;
  return &labManual;
}

static void IRAM_ATTR labIsr() {
  if (!labArmed) return;
  const uint32_t t = (uint32_t)esp_timer_get_time();
  const uint8_t lv = (REG_READ(GPIO_IN_REG) >> PIN_ECHO) & 1u;
  const uint8_t n = labEdgeN;
  if (n < 8) {
    labEdgeT[n] = t;
    labEdgeLv = (uint8_t)((labEdgeLv & ~(1u << n)) | ((uint32_t)lv << n));
  }
  if (n < 255) labEdgeN = (uint8_t)(n + 1);
  labLastEdge = t;
  labLastLv = lv;
  if (lv) labSeenRise = true;
  else if (labFirstOnly && labSeenRise) labArmed = false;  // first pulse only: stop at its fall
}

static int labBucket(uint32_t us) {
  if (!us) return 6;
  const float cm = us / 58.2f;
  if (cm < 20) return 0;
  if (cm < 25) return 1;
  if (cm < 33) return 2;
  if (cm < 45) return 3;
  if (cm < 100) return 4;
  return 5;
}

static void labStop(const char* why) {
  labReason = why;
  if (!labMode) return;
  labArmed = false;
  detachInterrupt(PIN_ECHO);
  pinMode(PIN_ECHO, INPUT);  // fix9: normal ranging always uses plain INPUT
  labMode = 0;
  labPend = false;
  lastAccept = 0;  // normal ranging starts from scratch: "--" until it has a valid batch
  LOG("LAB stopped (%s): %lu pings, heap free %lu block %lu\n", why, (unsigned long)(labSeq - labStartSeq),
      (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
}

static bool labStartP(const char* why, const char** err) {
  if (otaActive) { *err = "OTA running"; return false; }
  if (ESP.getMaxAllocHeap() < LAB_HEAP_MAX_MIN || ESP.getFreeHeap() < LAB_HEAP_FREE_MIN) { *err = "heap too low"; return false; }
  if (labMode) labStop("restarted");
  labClamp(labP);
  memset(labStats, 0, sizeof(labStats));
  memset(labH, 0, sizeof(labH));
  memset(labPc, 0, sizeof(labPc));
  labBatchHead = labBatchCount = labBatchValN = labBatchPings = 0;
  labStratReset();
  labRun++;
  labStartSeq = labSeq;
  labStep = 0;
  labInStep = 0;
  labBurstCnt = 0;
  labPend = false;
  labStepNew = true;
  labIdleNext = labP.preset == 0 && labP.idleMs > 0;  // manual idle: the first batch also waits
  labPauseWait = false;
  labGapFlags = 0;
  labLastTrigUs = 0;
  labFirstOnly = labP.capture == LCAP_FIRST;
  labLastTempMs = millis();
  sampleBoardTemp();  // install the sensor now, so the first timed read is not slow
  labLastTempEnd = (uint32_t)esp_timer_get_time();
  labTempEver = true;
  labDeadline = millis() + (uint32_t)labP.minutes * 60000u;
  labNextUs = (uint32_t)esp_timer_get_time() + 50000 + (labIdleNext ? (uint32_t)labP.idleMs * 1000u : 0);
  labReason = why;
  pinMode(PIN_ECHO, labP.pull == 1 ? INPUT_PULLUP : labP.pull == 2 ? INPUT_PULLDOWN : INPUT);  // fix9 knob
  attachInterrupt(PIN_ECHO, labIsr, CHANGE);
  labMode = 1;
  smoothCm = NAN;
  readingStable = false;
  LOG("LAB started (%s): strat %u pull %u gate %u-%u, preset %u gap %u trig %u win %lu blank %u n %u filt %u temp %u idle %u cap %u, %u min\n", why,
      (unsigned)labP.strat, (unsigned)labP.pull, (unsigned)labP.minCm, (unsigned)labP.maxCm,
      (unsigned)labP.preset, (unsigned)labP.gapMs, (unsigned)labP.trigUs, (unsigned long)labP.winUs, (unsigned)labP.blankCm,
      (unsigned)labP.batchN, (unsigned)labP.filt, (unsigned)labP.tempPos, (unsigned)labP.idleMs, (unsigned)labP.capture,
      (unsigned)labP.minutes);
  return true;
}

// fix7 compatibility: mode 0 stop, 1..3 = preset with the current params
static bool labStart(uint8_t mode, uint16_t n, uint16_t minutes, const char** err) {
  if (mode == 0) { labStop("stopped by request"); return true; }
  if (mode > 3) { *err = "mode 0-3"; return false; }
  labP.preset = mode;
  labP.stepPings = n;
  labP.minutes = minutes ? minutes : LAB_MAX_MIN;
  return labStartP("preset", err);
}

static int labCmpF(const void* a, const void* b) {
  const float x = *(const float*)a, y = *(const float*)b;
  return x < y ? -1 : x > y ? 1 : 0;
}
static void labBatchPush(float cm) {
  labS.pn++;
  if (isnan(cm)) labS.noecho++;
  else {
    if (cm >= 21 && cm < 24) labS.p22++;
    if (cm >= 26 && cm <= 28) labS.p27++;
    if (cm < labP.minCm) { labS.close++; cm = NAN; }
    else if (cm > labP.maxCm) { labS.far++; cm = NAN; }
  }
  if (!isnan(cm) && labBatchValN < 50) labBatchVals[labBatchValN++] = cm;
  ++labBatchPings;
  const bool early = labP.strat == LS_KVALID && labBatchValN >= labP.kValid;  // collect until K valid
  if (labBatchPings < labP.batchN && !early) return;
  const uint8_t nValid = labBatchValN;
  const uint8_t filt = labP.strat == LS_NEWPING || labP.strat == LS_KVALID ? LF_MEDIAN : labP.filt;
  float v = NAN;
  if (labBatchValN) {
    if (filt == LF_RAW) {
      v = labBatchVals[labBatchValN - 1];
    } else {
      qsort(labBatchVals, labBatchValN, sizeof(float), labCmpF);
      if (filt == LF_MEDIAN) {
        v = labBatchVals[labBatchValN / 2];
      } else {  // mode of a 1 cm histogram: the most common bin, then the mean inside it
        int best = 0, bestN = 0;
        for (int i = 0; i < labBatchValN;) {
          int j = i;
          const int bin = (int)labBatchVals[i];
          while (j < labBatchValN && (int)labBatchVals[j] == bin) j++;
          if (j - i > bestN) { bestN = j - i; best = i; }
          i = j;
        }
        float s = 0;
        for (int k = best; k < best + bestN; k++) s += labBatchVals[k];
        v = s / bestN;
      }
    }
  }
  labBatchRing[labBatchHead] = isnan(v) ? LAB_NONE : (uint16_t)(v * 10 + 0.5f);
  labBatchHead = (uint8_t)((labBatchHead + 1) % 10);
  if (labBatchCount < 10) labBatchCount++;
  labBatchValN = labBatchPings = 0;
  labStratOut(v, nValid);
}

static void labFinalize(const LabStep& st, uint32_t nowUs, uint32_t winUs) {
  labArmed = false;
  LabRec r;
  memset(&r, 0, sizeof(r));
  r.seq = labSeq + 1;
  r.step = labStep;
  r.flags = labPendFlags;
  r.pre = labPre;
  r.gapUs = labStepGapUs;
  r.trigUs = labP.trigUs;
  for (int k = 0; k < 3; k++) r.rise[k] = r.fall[k] = LAB_NONE;
  r.tempUs = labPendTempUs;
  const uint8_t cnt = labEdgeN;
  const uint8_t n = cnt < 8 ? cnt : 8;
  r.edges = cnt;
  if (cnt > 8) r.flags |= LAB_FLAG_ISR_MORE;
  int pi = -1;
  for (uint8_t i = 0; i < n; i++) {
    uint32_t rel = labEdgeT[i] - labFallUs;
    if (rel > 65534) rel = 65534;
    if ((labEdgeLv >> i) & 1u) {
      pi++;
      if (pi < 3) r.rise[pi] = (uint16_t)rel;
    } else if (pi >= 0 && pi < 3 && r.fall[pi] == LAB_NONE) {
      r.fall[pi] = (uint16_t)rel;
    } else if (pi < 0) {
      r.flags |= LAB_FLAG_PRE_FALL;
    }
  }
  uint32_t pulses = (uint32_t)(pi + 1);
  if (cnt > 8) pulses += (cnt - 8) / 2;
  labPc[pulses > 3 ? 3 : pulses]++;
  if (!cnt && nowUs - labTrigUs >= winUs) r.flags |= LAB_FLAG_NOECHO_WIN;
  const uint32_t sinceTemp = labTempEver ? (labTrigUs - labLastTempEnd) : 0xFFFFFFFFu;
  r.sinceTemp = sinceTemp / 100 > 0xFFFE ? 0xFFFF : (uint16_t)(sinceTemp / 100);
  // the reading: capture mode + blanking
  const uint32_t blankUs = (uint32_t)(labP.blankCm * 58.2f);
  uint32_t w = 0;
  if (labP.capture == LCAP_PULSEIN) {
    if (labPulseInUs && labPulseInUs >= blankUs) w = labPulseInUs;
  } else {
    for (int k = 0; k < 3; k++) {
      if (r.rise[k] == LAB_NONE || r.fall[k] == LAB_NONE) break;
      const uint32_t wk = (uint32_t)(r.fall[k] - r.rise[k]);
      if (wk && wk >= blankUs) { w = wk; break; }
    }
  }
  const float cm = w ? w / 58.2f : NAN;
  r.readCm10 = w ? (uint16_t)(cm * 10 + 0.5f) : LAB_NONE;
  rawCm = cm;
  labH[w ? (cm >= 120 ? 23 : (int)(cm / 5)) : 24]++;
  labBatchPush(cm);
  labRing[labSeq % LAB_RING] = r;
  labSeq++;
  LabStat& s = labStats[labStep < 8 ? labStep : 7];
  s.n++;
  if (pulses > 1) s.multi++;
  if (!(r.flags & LAB_FLAG_STEP_FIRST) && r.gapUs) {
    s.gapSum += r.gapUs;
    s.gapN++;
  }
  s.hist[labBucket(w)]++;
  if (r.sinceTemp != 0xFFFF && r.sinceTemp < 1000) {
    s.tN++;
    s.tHist[labBucket(w)]++;
  }
}

static void labTrigger(uint32_t nowUs, uint8_t flags, uint16_t tempUs) {
  labPre = digitalRead(PIN_ECHO) == HIGH ? 1 : 0;
  labEdgeN = 0;
  labEdgeLv = 0;
  labSeenRise = false;
  labLastEdge = nowUs;
  labLastLv = labPre;
  labPulseInUs = 0;
  labArmed = true;
  labTrigUs = (uint32_t)esp_timer_get_time();
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(labP.trigUs);  // <= 1000 us (bounded)
  digitalWrite(PIN_TRIG, LOW);
  labFallUs = (uint32_t)esp_timer_get_time();
  labStepGapUs = labLastTrigUs ? labTrigUs - labLastTrigUs : 0;
  labLastTrigUs = labTrigUs;
  labPendFlags = flags | labGapFlags | (labStepNew ? LAB_FLAG_STEP_FIRST : 0) | (labIdleNext ? LAB_FLAG_AFTER_IDLE : 0);
  labGapFlags = 0;
  labPendTempUs = tempUs;
  labStepNew = false;
  labIdleNext = false;
  labAtDone = false;
  labPend = true;
  if (labP.capture == LCAP_PULSEIN) {  // old method: blocks up to min(window, 40 ms)
    const uint32_t to = labP.winUs < LAB_PULSEIN_CAP_US ? labP.winUs : LAB_PULSEIN_CAP_US;
    labPulseInUs = pulseIn(PIN_ECHO, HIGH, to);
  }
}

static void labService(uint32_t nowMs) {
  if (!labMode) return;
  static uint32_t lastChk = 0;
  if (otaActive) { labStop("OTA upload"); return; }
  if (nowMs - lastChk >= 1000) {
    lastChk = nowMs;
    if (ESP.getMaxAllocHeap() < LAB_HEAP_MAX_MIN || ESP.getFreeHeap() < LAB_HEAP_FREE_MIN) { labStop("low heap"); return; }
    if ((int32_t)(nowMs - labDeadline) >= 0) { labStop("time limit"); return; }
  }
  int ns = 0;
  const LabStep* steps = labSteps(labP.preset, &ns);
  if (labStep >= ns) labStep = 0;
  const LabStep& st = steps[labStep];
  const uint32_t nowUs = (uint32_t)esp_timer_get_time();
  // temperature read at an offset after the trigger (inside the window or in the gap)
  if (st.temp == LT_AT && !labAtDone && labLastTrigUs && nowUs - labLastTrigUs >= (uint32_t)labP.tempOffMs * 1000u &&
      nowMs - labLastTempMs >= labP.tempEveryMs) {
    labAtDone = true;
    labLastTempMs = nowMs;
    sampleBoardTemp();
    labLastTempEnd = (uint32_t)esp_timer_get_time();
    if (labPend) labPendFlags |= LAB_FLAG_TEMP_IN;
    else labGapFlags |= LAB_FLAG_TEMP_GAP;
    return;
  }
  if (labPend) {
    const uint32_t el = nowUs - labTrigUs;
    uint32_t win = labP.winUs;
    if (st.gapMs && (uint32_t)st.gapMs * 1000u < win) win = (uint32_t)st.gapMs * 1000u;
    bool done = el >= win;
    if (!done && st.gapMs == 0) done = labEdgeN > 0 && !labLastLv && nowUs - labLastEdge >= 4000;
    if (!done) return;
    labFinalize(st, nowUs, win);
    labPend = false;
    labInStep++;
    uint16_t idleAfter = 0;
    if (st.burst) {
      labBurstCnt++;
      if (labBurstCnt >= st.burst) {
        labBurstCnt = 0;
        idleAfter = st.idleMs;
        labIdleNext = true;
      }
    }
    if (idleAfter) labNextUs = nowUs + (uint32_t)idleAfter * 1000u;
    else if (st.gapMs == 0) labNextUs = nowUs + 500;
    else labNextUs = labTrigUs + (uint32_t)st.gapMs * 1000u;
    if (labP.preset && labInStep >= (uint32_t)labP.stepPings * st.mult) {
      const uint8_t doneIdx = labStep;
      labInStep = 0;
      labStep = (uint8_t)(labStep + 1 >= ns ? 0 : labStep + 1);
      labStepNew = true;
      labBurstCnt = 0;
      const LabStat& ss = labStats[doneIdx];
      LOG("LAB step %s done: n=%lu gap avg %lu us, multi %lu, none %lu, <20 %lu, 20-25 %lu, 25-45 %lu, >=45 %lu\n",
          steps[doneIdx].name, (unsigned long)ss.n, (unsigned long)(ss.gapN ? ss.gapSum / ss.gapN : 0),
          (unsigned long)ss.multi, (unsigned long)ss.hist[6], (unsigned long)ss.hist[0], (unsigned long)ss.hist[1],
          (unsigned long)(ss.hist[2] + ss.hist[3]), (unsigned long)(ss.hist[4] + ss.hist[5]));
    }
    return;
  }
  if ((int32_t)(nowUs - labNextUs) < 0) return;
  uint8_t flags = 0;
  uint16_t tempUs = 0;
  if ((st.temp == LT_BEFORE || st.temp == LT_PAUSE) && !labPauseWait && nowMs - labLastTempMs >= labP.tempEveryMs) {
    labLastTempMs = nowMs;
    const uint32_t t0 = (uint32_t)esp_timer_get_time();
    sampleBoardTemp();
    labLastTempEnd = (uint32_t)esp_timer_get_time();
    tempUs = (uint16_t)((labLastTempEnd - t0) > 65535 ? 65535 : (labLastTempEnd - t0));
    flags |= LAB_FLAG_TEMP_BEFORE;
    if (st.temp == LT_PAUSE) {
      labPauseWait = true;
      labNextUs = labLastTempEnd + 10000;
      labPendTempUs = tempUs;
      return;
    }
  }
  if (labPauseWait) {
    labPauseWait = false;
    flags |= LAB_FLAG_TEMP_BEFORE;
    tempUs = labPendTempUs;
  }
  labTrigger(nowUs, flags, tempUs);
}

static ChunkOut labCo;
static void labOut(const char* fmt, ...) {
  char b[400];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  labCo.add(b, strlen(b));  // buffered: one 1 KB chunk at a time, flushed by labEnd()
}
static void labEnd() {
  labCo.flush();
  server.sendContent("");
}
static void labU16(const char* sep, uint16_t v) {  // 0.1 cm value as cm, -1 = none
  if (v == LAB_NONE) labOut("%s-1", sep);
  else labOut("%s%u.%u", sep, (unsigned)(v / 10), (unsigned)(v % 10));
}
static void labParamsJson() {
  labOut("{\"gap\":%u,\"trig\":%u,\"win\":%lu,\"blank\":%u,\"n\":%u,\"filt\":%u,\"temp\":%u,\"toff\":%u,\"tev\":%u,"
         "\"idle\":%u,\"cap\":%u,\"preset\":%u,\"sp\":%u,\"min\":%u,",
         (unsigned)labP.gapMs, (unsigned)labP.trigUs, (unsigned long)labP.winUs, (unsigned)labP.blankCm, (unsigned)labP.batchN,
         (unsigned)labP.filt, (unsigned)labP.tempPos, (unsigned)labP.tempOffMs, (unsigned)labP.tempEveryMs, (unsigned)labP.idleMs,
         (unsigned)labP.capture, (unsigned)labP.preset, (unsigned)labP.stepPings, (unsigned)labP.minutes);
  labOut("\"strat\":%u,\"pull\":%u,\"minc\":%u,\"maxc\":%u,\"k\":%u,\"tol\":%u,\"ema\":%u,\"jump\":%u}",
         (unsigned)labP.strat, (unsigned)labP.pull, (unsigned)labP.minCm, (unsigned)labP.maxCm, (unsigned)labP.kValid,
         (unsigned)labP.tolCm, (unsigned)labP.emaPct, (unsigned)labP.jumpCm);
}
static void labStratJson() {
  labOut(",\"s\":{\"pn\":%lu,\"p22\":%lu,\"p27\":%lu,\"close\":%lu,\"far\":%lu,\"noecho\":%lu,\"batches\":%lu,"
         "\"out\":%lu,\"fail\":%lu,\"o22\":%lu,\"o27\":%lu,\"oh\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu],\"last\":[",
         (unsigned long)labS.pn, (unsigned long)labS.p22, (unsigned long)labS.p27, (unsigned long)labS.close,
         (unsigned long)labS.far, (unsigned long)labS.noecho, (unsigned long)labS.batches, (unsigned long)labS.out,
         (unsigned long)labS.fail, (unsigned long)labS.o22, (unsigned long)labS.o27, (unsigned long)labS.oh[0],
         (unsigned long)labS.oh[1], (unsigned long)labS.oh[2], (unsigned long)labS.oh[3], (unsigned long)labS.oh[4],
         (unsigned long)labS.oh[5], (unsigned long)labS.oh[6]);
  for (int i = 0; i < labSCount; i++) labU16(i ? "," : "", labSRing[(labSHead + 10 - labSCount + i) % 10]);
  labOut("]}");
}

// GET /api/lab/live: small live view for the /lab page (about 1.2-1.8 KB), streamed.
static void handleLabLive() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");
  int ns = 0;
  const LabStep* steps = labSteps(labP.preset, &ns);
  labOut("{\"on\":%u,\"run\":%u,\"reason\":\"%s\",\"step\":\"%s\",\"n\":%lu,\"seq\":%lu,\"left_s\":%ld,\"heap\":%lu,"
         "\"heap_max\":%lu,\"min_free\":%lu,\"saved\":%u,\"auto\":%u,\"p\":",
         (unsigned)labMode, (unsigned)labRun, labReason, labMode ? steps[labStep < ns ? labStep : 0].name : "-",
         (unsigned long)(labSeq - labStartSeq), (unsigned long)labSeq,
         labMode ? (long)((int32_t)(labDeadline - millis()) / 1000) : 0L, (unsigned long)ESP.getFreeHeap(),
         (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)ESP.getMinFreeHeap(), (unsigned)labHasSaved, (unsigned)labAuto);
  labParamsJson();
  labStratJson();
  labOut(",\"pc\":[%lu,%lu,%lu,%lu],\"h\":[", (unsigned long)labPc[0], (unsigned long)labPc[1], (unsigned long)labPc[2],
         (unsigned long)labPc[3]);
  for (int i = 0; i < 25; i++) labOut("%s%lu", i ? "," : "", (unsigned long)labH[i]);
  labOut("],\"batch\":[");
  for (int i = 0; i < labBatchCount; i++) {
    const int idx = (labBatchHead + 10 - labBatchCount + i) % 10;
    labU16(i ? "," : "", labBatchRing[idx]);
  }
  labOut("],\"cm\":[");
  const uint32_t newest = labSeq;
  uint32_t from = newest > 60 ? newest - 60 : 0;
  if (from < labStartSeq) from = labStartSeq;
  bool first = true;
  for (uint32_t q = from; q < newest; q++) {
    const LabRec& r = labRing[q % LAB_RING];
    if (r.seq != q + 1) continue;
    labU16(first ? "" : ",", r.readCm10);
    first = false;
  }
  labOut("],\"last\":[");
  from = newest > 8 ? newest - 8 : 0;
  if (from < labStartSeq) from = labStartSeq;
  first = true;
  for (uint32_t q = newest; q-- > from;) {  // newest first
    const LabRec& r = labRing[q % LAB_RING];
    if (r.seq != q + 1) continue;
    int pulses = 0;
    for (int k = 0; k < 3; k++) if (r.rise[k] != LAB_NONE) pulses++;
    labOut("%s[%lu,", first ? "" : ",", (unsigned long)r.seq);
    labU16("", r.readCm10);
    labOut(",%d", pulses);
    for (int k = 0; k < 3; k++)
      labOut(",%ld,%ld", r.rise[k] == LAB_NONE ? -1L : (long)r.rise[k], r.fall[k] == LAB_NONE ? -1L : (long)r.fall[k]);
    labOut(",%lu.%lu,%u]", (unsigned long)(r.gapUs / 1000), (unsigned long)((r.gapUs % 1000) / 100), (unsigned)r.flags);
    first = false;
  }
  labOut("]}");
  labEnd();
}

// GET /api/lab: state, heap, per-step totals since the test started.
static void handleLabJson() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");
  int ns = 0;
  const LabStep* steps = labSteps(labP.preset, &ns);
  labOut("{\"fw\":\"" FW_VERSION "\",\"mode\":%u,\"preset\":%u,\"run\":%u,\"reason\":\"%s\",\"n_per_step\":%u,\"pings\":%lu,"
         "\"start_seq\":%lu,\"newest\":%lu,\"ring\":%u,\"left_s\":%ld,\"heap\":%lu,\"heap_max\":%lu,\"min_free\":%lu,"
         "\"step\":\"%s\",\"p\":",
         (unsigned)labMode, (unsigned)labP.preset, (unsigned)labRun, labReason, (unsigned)labP.stepPings,
         (unsigned long)(labSeq - labStartSeq), (unsigned long)labStartSeq, (unsigned long)labSeq, (unsigned)LAB_RING,
         labMode ? (long)((int32_t)(labDeadline - millis()) / 1000) : 0L, (unsigned long)ESP.getFreeHeap(),
         (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)ESP.getMinFreeHeap(), labMode ? steps[labStep < ns ? labStep : 0].name : "-");
  labParamsJson();
  labOut(",\"steps\":[");
  for (int i = 0; i < ns && i < 8; i++) {
    const LabStat& s = labStats[i];
    labOut("%s{\"name\":\"%s\",\"gap_ms\":%u,\"temp\":%u,\"n\":%lu,\"gap_us_avg\":%lu,\"multi\":%lu,"
           "\"hist\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu],\"after_temp_n\":%lu,\"after_temp_hist\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu]}",
           i ? "," : "", steps[i].name, (unsigned)steps[i].gapMs, (unsigned)steps[i].temp, (unsigned long)s.n,
           (unsigned long)(s.gapN ? s.gapSum / s.gapN : 0), (unsigned long)s.multi, (unsigned long)s.hist[0],
           (unsigned long)s.hist[1], (unsigned long)s.hist[2], (unsigned long)s.hist[3], (unsigned long)s.hist[4],
           (unsigned long)s.hist[5], (unsigned long)s.hist[6], (unsigned long)s.tN, (unsigned long)s.tHist[0],
           (unsigned long)s.tHist[1], (unsigned long)s.tHist[2], (unsigned long)s.tHist[3], (unsigned long)s.tHist[4],
           (unsigned long)s.tHist[5], (unsigned long)s.tHist[6]);
  }
  labOut("]");
  labStratJson();
  labOut(",\"pc\":[%lu,%lu,%lu,%lu]", (unsigned long)labPc[0], (unsigned long)labPc[1], (unsigned long)labPc[2],
         (unsigned long)labPc[3]);
  labOut(",\"hist_names\":[\"lt20\",\"20_25\",\"25_33\",\"33_45\",\"45_100\",\"ge100\",\"none\"]}");
  labEnd();
}

// GET /api/lab.csv?from=SEQ: at most LAB_RING stored pings, streamed in 1 KB chunks.
static void handleLabCsv() {
  uint32_t from = server.hasArg("from") ? strtoul(server.arg("from").c_str(), nullptr, 10) : 0;
  const uint32_t newest = labSeq;
  const uint32_t oldest = newest > LAB_RING ? newest - LAB_RING : 0;
  if (from < oldest) from = oldest;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("X-Lab-Oldest", String((unsigned long)oldest));
  server.sendHeader("X-Lab-Newest", String((unsigned long)newest));
  server.sendHeader("Content-Disposition", "attachment; filename=lab.csv");
  server.send(200, "text/csv", "");
  ChunkOut o;
  const char* hdr =
      "seq,run,step,gap_us,pre,rise1,fall1,w1,cm1,rise2,fall2,edges,since_temp_us,temp_us,flags,read_cm,trig_us,rise3,fall3\n";
  o.add(hdr, strlen(hdr));
  int ns = 0;
  const LabStep* steps = labSteps(labP.preset, &ns);
  for (uint32_t q = from; q < newest; q++) {
    const LabRec& r = labRing[q % LAB_RING];
    if (r.seq != q + 1) continue;
    char b[180], r1[8] = "", f1[8] = "", w1[8] = "", c1[8] = "", r2[8] = "", f2[8] = "", st[12] = "", rc[8] = "", r3[8] = "",
                 f3[8] = "";
    if (r.rise[0] != LAB_NONE) snprintf(r1, sizeof(r1), "%u", (unsigned)r.rise[0]);
    if (r.fall[0] != LAB_NONE) snprintf(f1, sizeof(f1), "%u", (unsigned)r.fall[0]);
    if (r.rise[0] != LAB_NONE && r.fall[0] != LAB_NONE) {
      snprintf(w1, sizeof(w1), "%u", (unsigned)(r.fall[0] - r.rise[0]));
      snprintf(c1, sizeof(c1), "%.1f", (r.fall[0] - r.rise[0]) / 58.2f);
    }
    if (r.rise[1] != LAB_NONE) snprintf(r2, sizeof(r2), "%u", (unsigned)r.rise[1]);
    if (r.fall[1] != LAB_NONE) snprintf(f2, sizeof(f2), "%u", (unsigned)r.fall[1]);
    if (r.rise[2] != LAB_NONE) snprintf(r3, sizeof(r3), "%u", (unsigned)r.rise[2]);
    if (r.fall[2] != LAB_NONE) snprintf(f3, sizeof(f3), "%u", (unsigned)r.fall[2]);
    if (r.readCm10 != LAB_NONE) snprintf(rc, sizeof(rc), "%u.%u", (unsigned)(r.readCm10 / 10), (unsigned)(r.readCm10 % 10));
    if (r.sinceTemp != 0xFFFF) snprintf(st, sizeof(st), "%lu", (unsigned long)r.sinceTemp * 100ul);
    snprintf(b, sizeof(b), "%lu,%u,%s,%lu,%u,%s,%s,%s,%s,%s,%s,%u,%s,%u,%u,%s,%u,%s,%s\n", (unsigned long)r.seq, (unsigned)labRun,
             r.step < ns ? steps[r.step].name : "?", (unsigned long)r.gapUs, (unsigned)r.pre, r1, f1, w1, c1, r2, f2,
             (unsigned)r.edges, st, (unsigned)r.tempUs, (unsigned)r.flags, rc, (unsigned)r.trigUs, r3, f3);
    o.add(b, strlen(b));
  }
  o.flush();
  server.sendContent("");
}

// POST /lab?mode=0..3[&n=60][&min=15]: fix7-compatible start / stop (preset with current params).
static void handleLabPost() {
  const uint8_t mode = (uint8_t)(server.hasArg("mode") ? atoi(server.arg("mode").c_str()) : 0);
  const uint16_t n = (uint16_t)(server.hasArg("n") ? atoi(server.arg("n").c_str()) : LAB_PINGS);
  uint16_t mins = (uint16_t)(server.hasArg("min") ? atoi(server.arg("min").c_str()) : LAB_MAX_MIN);
  const char* err = "";
  if (!labStart(mode, n, mins, &err)) {
    server.send(409, "text/plain", err);
    return;
  }
  server.send(200, "text/plain", mode ? "lab started" : "lab stopped");
}

// Read the form args into p; every value is bounded by labClamp().
static void labArgs(LabParams& p) {
  auto g = [](const char* k, long cur) -> long { return server.hasArg(k) ? atol(server.arg(k).c_str()) : cur; };
  long v;
  v = g("gap", p.gapMs);      p.gapMs = (uint16_t)(v <= 0 ? 0 : labClampL(v, 18, 2000));
  v = g("trig", p.trigUs);    p.trigUs = (uint16_t)labClampL(v, 10, 1000);
  v = g("win", p.winUs);      p.winUs = (uint32_t)labClampL(v, 2000, 120000);
  v = g("blank", p.blankCm);  p.blankCm = (uint8_t)labClampL(v, 0, 100);
  v = g("n", p.batchN);       p.batchN = (uint8_t)labClampL(v, 1, 50);
  v = g("filt", p.filt);      p.filt = (uint8_t)labClampL(v, 0, 2);
  v = g("temp", p.tempPos);   p.tempPos = (uint8_t)labClampL(v, 0, 3);
  v = g("toff", p.tempOffMs); p.tempOffMs = (uint16_t)labClampL(v, 0, 1000);
  v = g("tev", p.tempEveryMs); p.tempEveryMs = (uint16_t)labClampL(v, 100, 10000);
  v = g("idle", p.idleMs);    p.idleMs = (uint16_t)labClampL(v, 0, 10000);
  v = g("cap", p.capture);    p.capture = (uint8_t)labClampL(v, 0, 2);
  v = g("preset", p.preset);  p.preset = (uint8_t)labClampL(v, 0, 3);
  v = g("sp", p.stepPings);   p.stepPings = (uint16_t)labClampL(v, 20, 500);
  v = g("min", p.minutes);    p.minutes = (uint16_t)labClampL(v, 1, 120);
  v = g("strat", p.strat);    p.strat = (uint8_t)labClampL(v, 0, LS_KALMAN);
  v = g("pull", p.pull);      p.pull = (uint8_t)labClampL(v, 0, 2);
  v = g("minc", p.minCm);     p.minCm = (uint8_t)labClampL(v, 0, 250);
  v = g("maxc", p.maxCm);     p.maxCm = (uint8_t)labClampL(v, 1, 250);
  v = g("k", p.kValid);       p.kValid = (uint8_t)labClampL(v, 1, 50);
  v = g("tol", p.tolCm);      p.tolCm = (uint8_t)labClampL(v, 1, 50);
  v = g("ema", p.emaPct);     p.emaPct = (uint8_t)labClampL(v, 1, 100);
  v = g("jump", p.jumpCm);    p.jumpCm = (uint8_t)labClampL(v, 1, 100);
  labClamp(p);
}
static void labReply(int code, const char* msg) {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(code, "application/json", "");
  labOut("{\"ok\":%s,\"msg\":\"%s\",\"on\":%u,\"saved\":%u,\"auto\":%u,\"p\":", code == 200 ? "true" : "false", msg,
         (unsigned)labMode, (unsigned)labHasSaved, (unsigned)labAuto);
  labParamsJson();
  labOut("}");
  labEnd();
}
// POST /lab/apply?gap=&trig=&...: (re)start the lab with these values (not saved).
static void handleLabApply() {
  LabParams p = labP;
  labArgs(p);
  labP = p;
  const char* err = "";
  if (!labStartP("web apply", &err)) { labReply(409, err); return; }
  labReply(200, "lab running");
}
static void handleLabStop() {
  labStop("stopped by request");
  labReply(200, "normal mode");
}
// POST /lab/save?...&auto=0|1: store the values in NVS namespace "lab" (does not start anything).
static void handleLabSave() {
  LabParams p = labP;
  labArgs(p);
  if (labMode && memcmp(&p, &labP, sizeof(p)) != 0) labStop("params saved, press Apply");
  labP = p;
  const bool a = server.hasArg("auto") && atoi(server.arg("auto").c_str()) == 1;
  if (!labSaveParams(a)) { labReply(500, "NVS write failed"); return; }
  labReply(200, a ? "saved, lab starts after reboot" : "saved (normal mode after reboot)");
}
// POST /lab/reset: clear the "lab" namespace only, defaults back, lab stopped.
static void handleLabReset() {
  labStop("lab params reset");
  const bool ok = labClearSaved();
  labReply(ok ? 200 : 500, ok ? "lab params reset to defaults" : "NVS clear failed");
}

// GET /lab: the lab page, served from flash (PROGMEM), no heap copy.
static const char LAB_HTML[] PROGMEM = R"LABPAGE(<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Tank echo lab</title><style>body{font-family:sans-serif;margin:8px;max-width:760px}input,select{width:7em}td{padding:2px 4px;font-size:14px}
button{margin:2px}#h span{display:inline-block;background:#48c;vertical-align:bottom;width:12px;margin-right:2px}#h{height:82px;border-bottom:1px solid #999}
pre{font-size:12px;background:#f4f4f4;padding:4px;overflow-x:auto}#st{font-weight:bold;margin:4px 0}.n{color:#666;font-size:12px}</style></head><body>
<h3>Tank echo lab (fix9)</h3><div id=st>loading...</div>
<table>
<tr><td>Ping gap ms (0 = next ping as soon as the echo is over)<td><input id=gap type=number><td class=n>0 or 18-2000
<tr><td>Trigger pulse width &micro;s<td><input id=trig type=number><td class=n>10-1000
<tr><td>Listen window &micro;s (also pulseIn timeout, max 40000)<td><input id=win type=number><td class=n>2000-120000
<tr><td>Ignore pulses shorter than cm (blanking)<td><input id=blank type=number><td class=n>0-100
<tr><td>Pings per batch<td><input id=n type=number><td class=n>1-50
<tr><td>Batch filter<td><select id=filt><option value=0>raw (last ping)<option value=1>median<option value=2>mode (1 cm histogram)</select>
<tr><td>Temperature read<td><select id=temp><option value=0>off<option value=1>right before ping<option value=2>at offset after trigger<option value=3>before + 10 ms pause</select>
<tr><td>Temp offset ms (keep below gap) / every ms<td><input id=toff type=number> <input id=tev type=number><td class=n>0-1000 / 100-10000
<tr><td>Idle (silence) before each batch ms<td><input id=idle type=number><td class=n>0-10000
<tr><td>Echo capture<td><select id=cap><option value=0>first pulse only<option value=1>all edges (2nd/3rd pulse)<option value=2>pulseIn (old method)</select>
<tr><td>Preset (overrides gap/temp/idle)<td><select id=preset><option value=0>manual (values above)<option value=1>gap sweep<option value=2>temperature-read policy<option value=3>first ping after idle</select>
<tr><td>Pings per preset step / time limit min<td><input id=sp type=number> <input id=min type=number><td class=n>20-500 / 1-120
<tr><td>Strategy after the batch<td><select id=strat><option value=0>none (fix8)<option value=1>NewPing ping_median<option value=2>collect K valid, median<option value=3>two batches agree<option value=4>median + EMA<option value=5>jump reject<option value=6>1D Kalman</select>
<tr><td>ECHO input<td><select id=pull><option value=0>plain input<option value=1>pull-up<option value=2>pull-down</select>
<tr><td>Valid range gate min / max cm<td><input id=minc type=number> <input id=maxc type=number><td class=n>0-250 / 1-250
<tr><td>K valid / agree tol cm / EMA % / max jump cm<td><input id=k type=number> <input id=tol type=number> <input id=ema type=number> <input id=jump type=number>
</table>
<div>Project presets: <button onclick="pj({gap:29,trig:10,n:9,filt:1,strat:1,minc:0,maxc:120,win:30000})">NewPing median 9</button>
<button onclick="pj({gap:100,trig:20,n:50,k:25,strat:2,minc:0,maxc:120,win:40000})">25 valid of 50 @100 ms</button>
<button onclick="pj({gap:60,trig:12,n:5,filt:1,strat:1,minc:25,maxc:160,win:45000})">SR04M gauge: 12 us, 60 ms, gate 25</button>
<button onclick="pj({gap:60,trig:10,n:5,filt:1,strat:1,minc:25,maxc:250,win:30000})">ESPHome median 5</button>
<button onclick="pj({gap:60,trig:20,n:5,filt:1,strat:4,ema:30,minc:18,maxc:115,win:30000})">AquaSync median+EMA</button>
<button onclick="pj({gap:100,trig:15,n:1,filt:0,strat:3,tol:1,minc:0,maxc:120,win:40000})">Two agree, 15 us</button>
<button onclick="pj({gap:60,trig:20,n:5,filt:1,strat:5,jump:10,tol:2,minc:0,maxc:120})">Jump reject</button>
<button onclick="pj({gap:60,trig:20,n:5,filt:1,strat:6,minc:0,maxc:120})">Kalman</button></div>
<div class=n>Sensor power-cycle: not possible, the JSN VCC is wired to the board 5V pin (no GPIO switch).</div>
<button onclick=ap()><b>Apply (start lab)</b></button><button onclick="po('/lab/stop')">Back to normal mode</button>
<button onclick=pr(1)>Preset: gap sweep</button><button onclick=pr(2)>Preset: temp read</button><button onclick=pr(3)>Preset: idle first ping</button><br>
<label><input type=checkbox id=auto style="width:auto"> start lab after reboot</label>
<button onclick=sv()>Save as default</button><button onclick="if(confirm('Reset lab params to defaults?'))po('/lab/reset')">Reset lab params</button>
<a href="/api/lab.csv" download="lab.csv"><button>Download CSV</button></a> <a href="/api/lab">summary</a> | <a href="/">main page</a>
<div id=m class=n></div>
<h4>Last 60 readings (cm, red = ping, blue line = batch result)</h4>
<canvas id=c width=600 height=170 style="width:100%;max-width:600px;border:1px solid #ccc"></canvas>
<div class=n>Histogram of readings since Apply: 5 cm bins 0-120 cm, last bar = no echo (hover for count)</div><div id=h></div><div id=hl class=n></div>
<pre id=l></pre>
<script>
var F=['gap','trig','win','blank','n','filt','temp','toff','tev','idle','cap','preset','sp','min','strat','pull','minc','maxc','k','tol','ema','jump'],filled=0;
function pj(o){$('preset').value=0;$('blank').value=0;$('temp').value=0;$('idle').value=0;$('cap').value=1;for(var k in o)$(k).value=o[k];ap()}
function $(i){return document.getElementById(i)}
function q(){return F.map(function(k){return k+'='+encodeURIComponent($(k).value)}).join('&')}
function po(u){$('m').textContent='...';return fetch(u,{method:'POST'}).then(function(r){return r.json()}).then(function(j){$('m').textContent=j.msg;fill(j.p);tick()}).catch(function(e){$('m').textContent='error '+e})}
function ap(){po('/lab/apply?'+q())}
function sv(){po('/lab/save?'+q()+'&auto='+($('auto').checked?1:0))}
function pr(x){$('preset').value=x;ap()}
function fill(p){if(p)F.forEach(function(k){if(p[k]!=null)$(k).value=p[k]})}
function tick(){fetch('/api/lab/live').then(function(r){return r.json()}).then(function(j){
if(!filled){fill(j.p);$('auto').checked=!!j.auto;filled=1}
$('st').textContent=(j.on?'LAB RUNNING (step '+j.step+', '+j.n+' pings, '+j.left_s+' s left) - normal ranging paused':'Normal mode ('+j.reason+')')+
' | heap '+j.heap+' max '+j.heap_max+' min '+j.min_free+(j.saved?' | saved defaults'+(j.auto?' (auto start)':''):'');
var c=$('c').getContext('2d'),W=600,H=170,y,i;c.clearRect(0,0,W,H);c.fillStyle='#ddd';c.font='10px sans-serif';
for(y=0;y<=120;y+=20){var yy=H-y*H/120;c.fillRect(0,yy,W,1);c.fillStyle='#888';c.fillText(y,2,yy-1);c.fillStyle='#ddd'}
c.fillStyle='#d22';j.cm.forEach(function(v,i){var x=20+i*(W-24)/60;if(v<0){c.fillStyle='#bbb';c.fillRect(x,H-6,5,5);c.fillStyle='#d22';return}c.fillRect(x,H-Math.min(v,120)*H/120-2,5,4)});
var b=j.batch.filter(function(v){return v>=0});if(b.length){var lb=b[b.length-1];c.fillStyle='#22d';c.fillRect(20,H-Math.min(lb,120)*H/120,W-24,1)}
var mx=1;j.h.forEach(function(v){if(v>mx)mx=v});
$('h').innerHTML=j.h.map(function(v,i){return '<span title="'+(i<24?(i*5)+'-'+(i*5+5)+' cm':'no echo')+': '+v+'" style="height:'+Math.round(80*v/mx)+'px;'+(i==24?'background:#999':'')+'"></span>'}).join('');
var top=[];j.h.forEach(function(v,i){if(v)top.push([v,i])});top.sort(function(a,b){return b[0]-a[0]});
$('hl').textContent='top bins: '+top.slice(0,5).map(function(t){return (t[1]<24?(t[1]*5)+'-'+(t[1]*5+5)+'cm':'none')+' x'+t[0]}).join(', ');
var S=j.s,t='strategy: pings '+S.pn+' (22cm '+S.p22+', 26-28cm '+S.p27+', gate close/far '+S.close+'/'+S.far+', no echo '+S.noecho+') | outputs '+S.out+' ok / '+S.fail+' fail (22cm '+S.o22+', 26-28cm '+S.o27+') last: '+S.last.map(function(v){return v<0?'--':v}).join(' ')+'\n'+'params now: '+JSON.stringify(j.p)+'\npulses per ping 0/1/2/3+: '+j.pc.join(' / ')+'\nbatch results (cm, newest last): '+j.batch.map(function(v){return v<0?'--':v}).join(' ')+
'\n\nnewest pings (rise/fall = us after TRIG; width/58.2 = cm):\n  seq    cm  pulses  rise1 fall1  rise2 fall2  rise3 fall3  gap_ms flags\n';
j.last.forEach(function(r){t+=r.map(function(v,i){return (v<0&&i!=1?'-':v<0?'--':v)}).join('  ')+'\n'});
t+='flags: 1 temp-before, 2 temp-in-window, 4 after-idle, 8 >8 edges, 16 no-echo, 32 echo-high-at-trigger, 64 temp-in-gap, 128 first-of-step';
$('l').textContent=t}).catch(function(e){$('st').textContent='no data: '+e})}
setInterval(tick,1000);tick();
</script></body></html>)LABPAGE";
static void handleLabPage() { server.send_P(200, "text/html", LAB_HTML); }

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
    sendPortal(400, pageErr);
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
  sendPortal(ok ? 200 : 400, msg);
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
    otaActive = false;
    server.send(500, "text/plain", Update.errorString());
    if (bleReleased) armReboot();  // Bluetooth memory was given up: restart clean
    return;
  }
  LOG("update ok, %u bytes, rebooting\n", (unsigned)Update.progress());
  server.send(200, "text/plain", "ok");
  armReboot();
}

static void handleUpdateUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaOk = false;
    otaActive = true;  // fix6: sensor work, BLE updates and watchdogs pause
    loopBeat = millis();
    // An upload is arriving through this image, so OTA works here: confirm it, so a
    // failed next image falls back to this one and not to an older one.
    markAppValid("OTA upload started through it");
    LOG("update %s, heap free %lu block %lu\n", up.filename.c_str(), (unsigned long)ESP.getFreeHeap(),
        (unsigned long)ESP.getMaxAllocHeap());
    if (ESP.getMaxAllocHeap() < OTA_BLE_RELEASE_BLOCK && !bleReleased) {
      BLEDevice::deinit(true);  // give the Bluetooth memory back; a reboot follows anyway
      bleReleased = true;
      LOG("update: Bluetooth released, block now %lu\n", (unsigned long)ESP.getMaxAllocHeap());
    }
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      LOG("update begin %s\n", Update.errorString());
      return;
    }
    otaOk = true;
  } else if (up.status == UPLOAD_FILE_WRITE) {
    loopBeat = millis();
    esp_task_wdt_reset();  // a whole upload runs inside one handleClient() call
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
    otaActive = false;
    LOGLN("update aborted (link dropped)");
    if (bleReleased) armReboot();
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
    sendPortal(200, "");  // fix6: streamed in 1 KB chunks, no 10 KB String
  });
  server.on("/api/status", HTTP_GET, []() {
    server.send(200, "application/json", statusJson());
    httpOkAt = millis();
  });
  server.on("/recovery", HTTP_GET, handleRecovery);  // fix6: tiny upload + reboot page
  server.on("/update", HTTP_GET, handleRecovery);
  server.on("/api/lab", HTTP_GET, handleLabJson);      // fix7: read-only test summary
  server.on("/api/lab.csv", HTTP_GET, handleLabCsv);   // fix7: read-only per-ping CSV
  server.on("/lab", HTTP_POST, handleLabPost);         // fix7: start/stop a test
  server.on("/lab", HTTP_GET, handleLabPage);          // fix8: lab page (PROGMEM)
  server.on("/api/lab/live", HTTP_GET, handleLabLive); // fix8: live view JSON (<2 KB)
  server.on("/lab/apply", HTTP_POST, handleLabApply);  // fix8: start lab with params
  server.on("/lab/stop", HTTP_POST, handleLabStop);    // fix8: back to normal mode
  server.on("/lab/save", HTTP_POST, handleLabSave);    // fix8: save params to NVS "lab"
  server.on("/lab/reset", HTTP_POST, handleLabReset);  // fix8: clear NVS "lab" only
  server.on("/reboot", HTTP_POST, handleReboot);    // fix6: restart, no setting change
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
    char buf[256];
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
  realMacs(lan, wifi);
  char buf[TANK_PACKET_MAX];
  udpSeq++;
  const int used = snprintf(
      buf, sizeof(buf),
      "{\"mac\":\"%s\",\"lan\":\"%s\",\"wifi\":\"%s\",\"role\":\"tank\",\"id\":%u,\"seq\":%lu,\"fw\":\"%s\","
      "\"cm\":%.1f,\"raw\":%.1f,\"pct\":%.1f,\"ok\":%u,\"lvl\":%u,\"fault\":%u,\"top\":%u,\"empty\":%.1f,\"full\":%.1f,"
      "\"cr\":%u,\"rb\":%u,\"ls\":%u,\"cp\":[%u,%u,%u,%u,%u]}",
      lan, lan, wifi, TANK_ID, (unsigned long)udpSeq, FW_VERSION, isnan(cm) ? -1.0f : cm, isnan(rawCm) ? -1.0f : rawCm,
      isnan(pct) ? -1.0f : pct, ok ? 1u : 0u, levelWet ? 1u : 0u, sensorFault ? 1u : 0u, topLatched ? 1u : 0u,
      cfg.emptyCm, cfg.fullCm, (unsigned)cfg.critPct, (unsigned)cfg.resetPct, (unsigned)cfg.levelSolid,
      (unsigned)cfg.crit.count, (unsigned)cfg.crit.onMs, (unsigned)cfg.crit.innerMs, (unsigned)cfg.crit.groupMs,
      (unsigned)cfg.crit.times);
  if (used <= 0 || used >= (int)sizeof(buf)) return;
  // Steady 1 s rate: one subnet broadcast (plus 255.255.255.255 only on the static
  // fallback, so a phone on another subnet still hears it) and a unicast to the alarm.
  const bool peer = alarmSeen && alarmPeer[0] && millis() - alarmSeen < 60000;
  if (cfg.mode == MODE_AP && wifiUdp) {
    sendUdp(bcastOf(TANK_AP_IP, AP_MASK), buf);
    if (peer) sendUdp(alarmPeer, buf);
  } else if (cfg.mode == MODE_WIFI && wifiUdp && staUp) {
    sendUdp(bcastOf(WiFi.localIP(), WiFi.subnetMask()), buf);
    if (peer) sendUdp(alarmPeer, buf);
  } else if (cfg.mode == MODE_LAN && wifiUdp && ethIp[0]) {
    sendUdp(ETH.broadcastIP(), buf);
    if (ethStatic) sendUdp(IPAddress(255, 255, 255, 255), buf);
    if (peer) sendUdp(alarmPeer, buf);
  }
}

// 58.2 us per cm is the round trip near 20 C.
// When an air-temperature sensor is added, only this function should change.
static float echoUsToCm(unsigned long us) {
  if (us < 200 || us > 30000) return NAN;
  return (float)us / 58.2f;
}

// ---- ranging (redesign 2026-12-14) ----
// One ping every PING_GAP_MS (200 ms: the datasheet asks for >= 60 ms, the closed tank
// rings longer). Every ping goes to the level tracker (level_filter.h); once a second
// the tracker clusters the last 20 s of pings and follows the water. See that file.
static const uint32_t PING_GAP_MS = 200;
// pulseIn timeout covers the JSN-SR04T start delay (burst + processing, several ms)
// plus the echo itself; 9 ms was too short (no echo at all). Same as the old firmware.
static const unsigned long PING_TIMEOUT_US = 25000;
static const float SENSOR_MIN_CM = 25.5f;           // JSN-SR04T blind zone (~25 cm)
static const float TOP_RELEASE_CM = 27.0f;

static float pingCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(20);
  digitalWrite(PIN_TRIG, LOW);
  const unsigned long us = pulseIn(PIN_ECHO, HIGH, PING_TIMEOUT_US);
  const float cm = echoUsToCm(us);
  if (dbgRaw) LOG("PING us=%lu cm=%.1f\n", us, isnan(cm) ? -1.0f : cm);
  rawCm = cm;
  pingCount++;
  lastPingAt = millis();
  if (!isnan(cm)) lastEchoAt = lastPingAt;
  return cm;
}

static void serviceRange(uint32_t now) {
  static uint32_t lastPing = 0;
  static uint32_t lastUpd = 0;
  if (!lastPing || now - lastPing >= PING_GAP_MS) {
    lastPing = now;
    tracker.addPing(now, pingCm());
  }
  if (lastUpd && now - lastUpd < 1000) return;
  lastUpd = now;
  tracker.update(now);
  smoothCm = tracker.cm();
  readingStable = tracker.stable(now);
  spreadCm = tracker.spread();
  if (tracker.valid()) lastAccept = tracker.lastSupport();
  const uint16_t tot = tracker.totalN();
  const uint16_t val = tracker.validN();
  const uint16_t on = tracker.supportN() < val ? tracker.supportN() : val;
  lastValidPct = tot ? (uint8_t)((100u * val) / tot) : 0;
  lastNearPct = val ? (uint8_t)((100u * (val - on)) / val) : 0;  // valid pings NOT on the tracked level
  if (!isnan(smoothCm) && tracker.byTrack() && smoothCm <= SENSOR_MIN_CM) {
    if (!topLatched) LOG("TOP: level followed up to %.1f cm (sensor near limit): >= %u%%\n", smoothCm, (unsigned)cfg.critPct);
    topLatched = true;
  } else if (topLatched && (isnan(smoothCm) || smoothCm > TOP_RELEASE_CM || !tracker.byTrack())) {
    topLatched = false;
    LOGLN("TOP released");
  }
}

// The tracker drops the value after 60 s without an echo near the level: "fault",
// cm and pct go to -1 (the alarm and the app read -1 as "no value").
static void serviceFault(uint32_t now) {
  const bool bad = tracker.fault() || (!tracker.valid() && now > 90000);
  if (bad != sensorFault) {
    sensorFault = bad;
    LOGLN(bad ? "FAULT: no trustworthy echo, value dropped" : "FAULT cleared");
  }
}

// One status line every 5 s.
static void logRangeStatus(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 5000) return;
  last = now;
  LOG("RANGE cm=%.1f raw=%.1f spread=%.1f stable=%d fault=%d top=%d lvl=%d clusters=%d near%%=%u valid%%=%u jumps=%lu fw=%s\n",
      isnan(smoothCm) ? -1.0f : smoothCm, isnan(rawCm) ? -1.0f : rawCm, spreadCm, readingStable ? 1 : 0,
      sensorFault ? 1 : 0, topLatched ? 1 : 0, levelWet ? 1 : 0, tracker.clusters(), (unsigned)lastNearPct,
      (unsigned)lastValidPct, (unsigned long)tracker.jumps(), FW_VERSION);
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
  } else if (!strncasecmp(line, "LAB ", 4)) {
    const char* e = "";
    if (!labStart((uint8_t)atoi(line + 4), LAB_PINGS, LAB_MAX_MIN, &e)) LOG("LAB refused: %s\n", e);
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

// Real tank (Ajay, 2026-12-14): 100 cm deep, echo sensor on the lid, mounted accurately.
// The bottom 10 cm never empties (EMPTY = 90 cm from the sensor), the top 20 cm never
// fills (FULL = 20 cm): pct = (90 - cm) / 70 * 100. One time only (GEO_VER 3) the stored
// values are replaced (the board had 97/29 from an old calibration) and the trim cleared.
// Calibration on the web page keeps working after this.
static const uint8_t GEO_VER = 3;
static void migrateGeometry() {
  Preferences prefs;
  uint8_t geo = 0;
  if (prefs.begin("cfg", true)) {
    geo = prefs.getUChar("geo", 0);
    prefs.end();
  }
  if (geo >= GEO_VER) return;
  LOG("tank geometry: %.1f/%.1f -> 90.0/20.0 cm (one-time migration v%u)\n", cfg.emptyCm, cfg.fullCm, (unsigned)GEO_VER);
  cfg.emptyCm = 90.0f;
  cfg.fullCm = 20.0f;
  saveCfg(cfg);
  trimCm = 0;
  saveTrim();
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
  bootGuard();  // software rollback guard: counts boots of an image on trial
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
  readAppState();
  startRadio();
  startHttp();
  labLoadSaved();  // fix8: lab params from NVS "lab"; lab starts only if saved with auto
  if (labHasSaved && labAuto) {
    const char* e = "";
    if (!labStartP("auto start (saved)", &e)) LOG("LAB auto start refused: %s\n", e);
  }
  chosenIps();
  loopBeat = millis();
  {
    // Task watchdog on loop(): 20 s (nothing in loop may block that long; the OTA
    // upload handler feeds it per chunk).
    esp_task_wdt_config_t wc = {};
    wc.timeout_ms = 20000;
    wc.idle_core_mask = 0;
    wc.trigger_panic = true;
    esp_task_wdt_reconfigure(&wc);
    enableLoopWDT();
  }
  xTaskCreatePinnedToCore(healthTask, "health", 4096, nullptr, 1, nullptr, 0);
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
  if (!labMode && (lastTemp == 0 || now - lastTemp >= 2000)) {  // lab drives the temperature read itself
    lastTemp = now;
    sampleBoardTemp();
  }
  if (labMode) labService(now);  // fix7: lab replaces the normal ranging while it runs
  if (!otaActive) {  // fix6: no sensor work while an image is being written
    if (!labMode) serviceRange(now);
    serviceFault(now);
  }
  logRangeStatus(now);
  serviceHealth(now);
  if (cfg.mode != MODE_NONE && (lastSend == 0 || now - lastSend >= SEND_MS)) {
    lastSend = now;
    sendStatus(smoothCm, reportedPercent(), reportedOk());
  }
  if (!otaActive && !bleReleased) blePublishIp(bleIp());
  if (rebootAt && (int32_t)(now - rebootAt) >= 0) {
    // A deliberate reboot (save, reset, /reboot, OTA) of a still-pending image that is
    // working right now must not count as a failure, or the bootloader would roll back.
    if (pendingVerify && healthNow(now)) markAppValid("healthy at a requested reboot");
    ESP.restart();
  }
}
