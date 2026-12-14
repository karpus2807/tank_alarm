#include <Arduino.h>
#include <esp_mac.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>
#include <BLEDevice.h>
#include <Wire.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <U8g2lib.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "app_config.h"
#include "ble_name.h"

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R2, U8X8_PIN_NONE);
WebServer server(HTTP_PORT);
EthernetUDP UdpEth;
WiFiUDP UdpWifi;
EthernetServer ethHttp(HTTP_PORT);

static Cfg cfg;
static Cfg remote;
static bool ethReady = false;
static bool ethHw = false;
static bool wifiUdp = false;
static bool staUp = false;
static uint32_t dhcpStart = 0;
static uint32_t dhcpTry = 0;
static uint32_t staTry = 0;
// --- Wi-Fi link supervision (wifi-fix 2026-12-14) ---------------------------------
// STA_NONE       no home Wi-Fi configured (or LAN mode): hotspot only.
// STA_CONNECTING station-only attempt, hard timeout. The hotspot is OFF during the
//                attempt so the single radio never has to serve two channels.
// STA_UP         joined the router: hotspot + station together (the hotspot follows
//                the router channel, which is stable).
// STA_FALLBACK   attempt failed or link lost: hotspot ONLY (fixed channel, captive
//                DNS, port-80 redirect) and a periodic retry of the saved Wi-Fi.
enum StaState : uint8_t { STA_NONE, STA_CONNECTING, STA_UP, STA_FALLBACK };
static StaState staState = STA_NONE;
static uint32_t staStateAt = 0;
static uint32_t staLostAt = 0;
static uint32_t apCheckAt = 0;
static uint32_t lastHit = 0;  // last time somebody used the config page
static const uint32_t STA_CONNECT_TIMEOUT_MS = 20000;
static const uint32_t STA_LOST_GRACE_MS = 15000;
static const uint32_t STA_RETRY_MS = 180000;       // fallback -> try saved Wi-Fi again
static const uint32_t STA_USER_IDLE_MS = 600000;   // do not interrupt a user for this long
static const uint8_t AP_CHANNEL = 6;
static DNSServer dns;
static bool dnsOn = false;
static WebServer portal80(80);
static uint32_t rebootAt = 0;
static bool otaOk = false;
static bool muted = false;
static uint8_t relayOut = 0;
static uint8_t buzzMode = 0;
static uint8_t relayMode = 0;
static uint8_t relayHigh = 1;

static void setMuted(bool on) {
  muted = on;
  if (muted) {
    buzzMode = 0;
    relayMode = 0;
  }
}
static bool everConnected = false;
// Firmware version, printed at boot.
#define FW_VERSION "alarm-2026.12.14-redesign1"
// No valid level from the tank for SENSOR_HOLD_MS: the display shows ERR (no sound).
static const uint32_t SENSOR_HOLD_MS = 15000;
static bool sensorFaultActive = false;
static uint32_t badSince = 0;
static char ipBuf[16];
static char modeIpBuf[16];

struct TankStatus {
  float pct = NAN;
  float cm = NAN;
  bool level = false;
  bool fresh = true;
  bool fault = false;
  bool top = false;
  uint32_t lastRx = 0;
};
static TankStatus tank;

static void ipToBuf(const IPAddress& ip, char* out, size_t n) {
  snprintf(out, n, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
}

static void chosenIps() {
  ipToBuf(ALARM_AP_IP, ipBuf, sizeof(ipBuf));
  modeIpBuf[0] = 0;
  if (cfg.mode == MODE_WIFI && WiFi.status() == WL_CONNECTED && WiFi.localIP()[0]) {
    ipToBuf(WiFi.localIP(), modeIpBuf, sizeof(modeIpBuf));
  } else if (cfg.mode == MODE_LAN && ethReady && Ethernet.localIP()[0]) {
    ipToBuf(Ethernet.localIP(), modeIpBuf, sizeof(modeIpBuf));
  } else {
    strncpy(modeIpBuf, ipBuf, sizeof(modeIpBuf) - 1);
    modeIpBuf[sizeof(modeIpBuf) - 1] = 0;
  }
}

static const char* bleIp() {
  chosenIps();
  return modeIpBuf[0] ? modeIpBuf : ipBuf;
}

static void drawIpScreen() {
  chosenIps();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.setFontDirection(0);
  u8g2.drawStr(0, 14, modeName(cfg.mode));
  u8g2.drawStr(0, 32, bleIp());
  if (cfg.mode == MODE_WIFI && staState != STA_UP) u8g2.drawStr(0, 52, staState == STA_CONNECTING ? "joining wifi..." : "no wifi: AP alarm");
  else u8g2.drawStr(0, 52, "port 5005");
  u8g2.sendBuffer();
}

static void drawLive(float pct, float cm, bool borderOn) {
  int p = 0;
  bool havePct = !(isnan(pct) || pct < 0);
  if (havePct) {
    p = (int)(pct + 0.5f);
    if (p > 100) p = 100;
  }
  char top[8];
  char bot[12];
  if (sensorFaultActive && !tank.level) snprintf(top, sizeof(top), "ERR");
  else if (!havePct) snprintf(top, sizeof(top), "--%%");
  else snprintf(top, sizeof(top), "%d%%", p);
  if (isnan(cm) || cm < 0) snprintf(bot, sizeof(bot), "--");
  else snprintf(bot, sizeof(bot), "%d cm", (int)(cm + 0.5f));

  const int textH = 34;
  const int tx = 1;
  const int ty = textH + 2;
  const int neckW = 10;
  const int neckH = 12;
  const int bodyW = 116;
  const int bodyH = 64 - ty - 1;
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_7x13B_tf);
  u8g2.setFontDirection(1);
  int span = u8g2.getStrWidth(top);
  int y = (textH - span) / 2;
  if (y < 0) y = 0;
  u8g2.drawStr(34, y, top);
  u8g2.setFont(u8g2_font_6x12_tf);
  int digitY = y + span + 2;
  if (digitY > textH - 8) digitY = textH - 8;
  u8g2.drawStr(34, digitY, tank.level ? "1" : "0");
  u8g2.setFont(u8g2_font_5x7_tf);
  span = u8g2.getStrWidth(bot);
  y = (textH - span) / 2;
  if (y < 0) y = 0;
  u8g2.drawStr(108, y, bot);
  u8g2.setFontDirection(0);
  if (borderOn) {
    u8g2.drawFrame(tx, ty, bodyW, bodyH);
    const int neckY = ty + (bodyH - neckH) / 2;
    u8g2.drawFrame(tx + bodyW, neckY, neckW, neckH);
    u8g2.setDrawColor(0);
    u8g2.drawVLine(tx + bodyW, neckY + 1, neckH - 2);
    u8g2.setDrawColor(1);
  }
  const int SEGMENTS = 10;
  const int gap = 1;
  const int innerX = tx + 3;
  const int innerY = ty + 3;
  const int innerW = bodyW - 6;
  const int innerH = bodyH - 6;
  const int segW = (innerW - (SEGMENTS - 1) * gap) / SEGMENTS;
  const int barsOn = (!havePct || p <= 0) ? 0 : ((p + 9) / 10);
  const int on = (barsOn > SEGMENTS) ? SEGMENTS : barsOn;
  for (int i = 0; i < SEGMENTS; i++) {
    if (i < on) u8g2.drawBox(innerX + i * (segW + gap), innerY, segW, innerH);
  }
  u8g2.sendBuffer();
}

static void drawDisconnected() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.setFontDirection(0);
  u8g2.drawStr(4, 36, "DISCONNECTED");
  u8g2.sendBuffer();
}

static bool readPat(const char* json, const char* key, BeepPat& p) {
  char needle[12];
  snprintf(needle, sizeof(needle), "\"%s\":[", key);
  const char* s = strstr(json, needle);
  if (!s) return false;
  int a, b, c, d, e;
  if (sscanf(s + strlen(needle), "%d,%d,%d,%d,%d", &a, &b, &c, &d, &e) != 5) return false;
  p.count = (uint8_t)constrain(a, 1, 5);
  p.onMs = (uint16_t)constrain(b, 50, 10000);
  p.innerMs = (uint16_t)constrain(c, 0, 10000);
  p.groupMs = (uint16_t)constrain(d, 0, 10000);
  p.times = (uint8_t)constrain(e, 0, 20);
  return true;
}

static int jsonUInt(const char* json, const char* key, int fallback) {
  char needle[16];
  snprintf(needle, sizeof(needle), "\"%s\":", key);
  const char* s = strstr(json, needle);
  if (!s) return fallback;
  return atoi(s + strlen(needle));
}

static bool parseStatus(const char* json) {
  const char* pctp = strstr(json, "\"pct\":");
  const char* cmp = strstr(json, "\"cm\":");
  if (!pctp) return false;
  float pct = atof(pctp + 6);
  float cm = cmp ? atof(cmp + 5) : NAN;
  tank.pct = pct < 0 ? NAN : pct;
  tank.cm = cm < 0 ? NAN : cm;
  const char* okp = strstr(json, "\"ok\":");
  tank.fresh = okp ? atoi(okp + 5) != 0 : true;  // display only ("settling"), never silences
  const char* fp = strstr(json, "\"fault\":");
  tank.fault = fp && atoi(fp + 8) != 0;
  const char* lp = strstr(json, "\"lvl\":");
  tank.level = lp && atoi(lp + 6) != 0;
  const char* tp = strstr(json, "\"top\":");
  tank.top = tp && atoi(tp + 6) != 0;
  if (tank.level) tank.pct = 100.0f;
  tank.lastRx = millis();
  remote.critPct = (uint8_t)constrain(jsonUInt(json, "cr", remote.critPct), 50, 100);
  remote.resetPct = (uint8_t)constrain(jsonUInt(json, "rb", remote.resetPct), 1, 95);
  remote.levelSolid = (uint8_t)jsonUInt(json, "ls", remote.levelSolid) ? 1 : 0;
  readPat(json, "cp", remote.crit);
  return true;
}

// ---- Alarm logic (redesign 2026-12-14, Ajay) ----
// The alarm sounds ONLY when
//   (a) the tank's echo level reaches remote.critPct (95%) and stays there ECHO_ON_MS, or
//   (b) the tank's float level sensor reports 1 ("lvl":1).
// Nothing else ever sounds: no low/mid/high zones, no sensor-fault beeps, no link-loss
// beeps. ok:0 ("settling") no longer silences anything. The echo alarm clears when the
// level is below critPct - 2 (or the data is invalid) for ECHO_OFF_MS.
// Mute: touch 2 s (or the app) mutes a SOUNDING alarm; a muted alarm re-arms when the
// level falls from >= resetPct to below it (unchanged), or by touching again.
static const uint32_t LINK_MS = 25000;
static const uint32_t ECHO_ON_MS = 5000;
static const uint32_t ECHO_OFF_MS = 10000;
static bool echoAlarm = false;
static uint32_t echoAboveSince = 0;
static uint32_t echoBelowSince = 0;
static int lastZone = 0;

// 0 = quiet, 4 = echo level >= critPct, 5 = level sensor 1
static int updateZone() {
  const uint32_t now = millis();
  const bool linkedNow = tank.lastRx && now - tank.lastRx < LINK_MS;
  if (!linkedNow) {
    echoAlarm = false;
    echoAboveSince = echoBelowSince = 0;
    sensorFaultActive = false;
    badSince = 0;
    return 0;
  }
  const bool valid = !tank.fault && !isnan(tank.pct);
  if (!valid) {
    if (!badSince) badSince = now;
    if (!sensorFaultActive && now - badSince >= SENSOR_HOLD_MS) {
      sensorFaultActive = true;
      Serial.println("tank sensor: no valid level (shown as ERR, no sound)");
    }
  } else {
    badSince = 0;
    sensorFaultActive = false;
  }
  const bool above = valid && tank.pct >= remote.critPct;
  const bool below = !valid || tank.pct < remote.critPct - 2;
  if (above) {
    echoBelowSince = 0;
    if (!echoAboveSince) echoAboveSince = now;
    if (!echoAlarm && now - echoAboveSince >= ECHO_ON_MS) {
      echoAlarm = true;
      Serial.printf("ALARM: level %.1f%% >= %u%%\n", tank.pct, (unsigned)remote.critPct);
    }
  } else {
    echoAboveSince = 0;
    if (below) {
      if (!echoBelowSince) echoBelowSince = now;
      if (echoAlarm && now - echoBelowSince >= ECHO_OFF_MS) {
        echoAlarm = false;
        Serial.println("echo alarm cleared");
      }
    }
  }
  if (tank.level) return 5;
  return echoAlarm ? 4 : 0;
}

static uint32_t groupLen(const BeepPat& p) {
  uint8_t n = p.count ? p.count : 1;
  return (uint32_t)n * p.onMs + (n > 1 ? (uint32_t)(n - 1) * p.innerMs : 0);
}

static bool insideBeeps(const BeepPat& p, uint32_t t) {
  uint8_t n = p.count ? p.count : 1;
  for (uint8_t i = 0; i < n; i++) {
    if (t < p.onMs) return true;
    t -= p.onMs;
    if (i + 1 == n) return false;
    if (t < p.innerMs) return false;
    t -= p.innerMs;
  }
  return false;
}

static bool patternSound(const BeepPat& p, uint32_t elapsed, bool* busy) {
  const uint32_t glen = groupLen(p);
  if (glen == 0) {
    if (busy) *busy = false;
    return false;
  }
  if (p.times == 0) {
    const uint32_t cycle = glen + p.groupMs;
    if (busy) *busy = true;
    return insideBeeps(p, elapsed % (cycle ? cycle : glen));
  }
  const uint32_t total = (uint32_t)p.times * glen + (p.times > 1 ? (uint32_t)(p.times - 1) * p.groupMs : 0);
  if (elapsed >= total) {
    if (busy) *busy = false;
    return false;
  }
  if (busy) *busy = true;
  uint32_t t = elapsed;
  for (uint8_t g = 0; g < p.times; g++) {
    if (t < glen) return insideBeeps(p, t);
    t -= glen;
    if (g + 1 >= p.times) return false;
    if (t < p.groupMs) return false;
    t -= p.groupMs;
  }
  return false;
}

static int zoneMark = -1;
static uint32_t zoneStart = 0;

static bool alarmSound(uint32_t now, bool* busy) {
  const int zone = updateZone();
  if (zone != zoneMark) {
    zoneMark = zone;
    zoneStart = now;
  }
  if (busy) *busy = false;
  if (zone == 5 && remote.levelSolid) {
    if (busy) *busy = true;
    return true;  // level sensor: solid tone until mute
  }
  if (zone == 4 || zone == 5) return patternSound(remote.crit, now - zoneStart, busy);
  return false;
}

static void apStart() {
  WiFi.softAPConfig(ALARM_AP_IP, ALARM_AP_IP, AP_MASK);
  if (!WiFi.softAP(ALARM_SSID, cfg.apPass, AP_CHANNEL, 0, 4)) Serial.println("softAP failed");
  ipToBuf(ALARM_AP_IP, ipBuf, sizeof(ipBuf));
  Serial.printf("hotspot %s %s\n", ALARM_SSID, ipBuf);
}

static bool apIsUp() {
  return (WiFi.getMode() & WIFI_MODE_AP) && WiFi.softAPIP() == ALARM_AP_IP;
}

// Captive DNS only while the hotspot is the device's only way in.
static void captiveSet(bool on) {
  if (on && !dnsOn) {
    dns.start(53, "*", ALARM_AP_IP);
    dnsOn = true;
  } else if (!on && dnsOn) {
    dns.stop();
    dnsOn = false;
  }
}

static void staBegin() {
  // Station only: no softAP while we try, so the radio is not split across two channels.
  captiveSet(false);
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.begin(cfg.ssid, cfg.pass);
  WiFi.setAutoReconnect(false);
  staState = STA_CONNECTING;
  staStateAt = millis();
  staTry = staStateAt;
  staUp = false;
  Serial.printf("wifi -> %s (timeout %lus)\n", cfg.ssid, (unsigned long)(STA_CONNECT_TIMEOUT_MS / 1000));
}

static void staFallback() {
  Serial.printf("wifi failed (status %d): hotspot only, retry in %lus\n", (int)WiFi.status(),
                (unsigned long)(STA_RETRY_MS / 1000));
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_AP);
  apStart();
  captiveSet(true);
  staState = STA_FALLBACK;
  staStateAt = millis();
  staUp = false;
}

static void startRadio() {
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setHostname("alarm");
  const bool sta = cfg.mode == MODE_WIFI && cfg.ssid[0];
  if (sta) {
    staBegin();
  } else {
    WiFi.mode(WIFI_AP);
    apStart();
    captiveSet(true);
    staState = STA_NONE;
  }
  if (!wifiUdp) {
    UdpWifi.begin(GROUP_PORT);
    wifiUdp = true;
  }
  ipToBuf(ALARM_AP_IP, ipBuf, sizeof(ipBuf));
}

static void startPortal80() {
  portal80.onNotFound([]() {
    // Captive-portal probes and a plain http://192.168.5.1 both land on the real page.
    IPAddress me = portal80.client().localIP();
    String to = String("http://") + me.toString() + ":" + String(HTTP_PORT) + "/";
    portal80.sendHeader("Location", to, true);
    portal80.send(302, "text/plain", "");
  });
  portal80.begin();
}

static void startEthHw() {
  pinMode(PIN_ETH_CS, OUTPUT);
  digitalWrite(PIN_ETH_CS, HIGH);
  pinMode(PIN_ETH_RST, OUTPUT);
  digitalWrite(PIN_ETH_RST, LOW);
  delay(40);
  digitalWrite(PIN_ETH_RST, HIGH);
  delay(150);
  SPI.begin(PIN_ETH_SCK, PIN_ETH_MISO, PIN_ETH_MOSI, PIN_ETH_CS);
  Ethernet.init(PIN_ETH_CS);
}

static void serviceSta() {
  const uint32_t now = millis();
  // Self-heal the hotspot whenever it should be up (not during a station-only attempt).
  if (staState != STA_CONNECTING && now - apCheckAt >= 10000) {
    apCheckAt = now;
    if (!apIsUp()) {
      Serial.println("hotspot down, restarting");
      if (staState == STA_UP) WiFi.mode(WIFI_AP_STA);
      else WiFi.mode(WIFI_AP);
      apStart();
    }
  }
  if (cfg.mode != MODE_WIFI || !cfg.ssid[0]) return;
  switch (staState) {
    case STA_CONNECTING:
      if (WiFi.status() == WL_CONNECTED && WiFi.localIP()[0]) {
        staUp = true;
        staLostAt = 0;
        staState = STA_UP;
        staStateAt = now;
        Serial.printf("wifi ip %s\n", WiFi.localIP().toString().c_str());
        WiFi.setAutoReconnect(true);  // ride out short router blips while connected
        WiFi.mode(WIFI_AP_STA);       // hotspot comes back, on the router's channel
        apStart();
      } else if (now - staStateAt >= STA_CONNECT_TIMEOUT_MS) {
        staFallback();
      }
      break;
    case STA_UP:
      if (WiFi.status() == WL_CONNECTED) {
        staUp = true;
        staLostAt = 0;
      } else {
        staUp = false;
        if (!staLostAt) staLostAt = now;
        else if (now - staLostAt >= STA_LOST_GRACE_MS) {
          Serial.println("wifi lost, new attempt");
          staBegin();
        }
      }
      break;
    case STA_FALLBACK:
      if (now - staStateAt >= STA_RETRY_MS) {
        // Do not pull the hotspot from under somebody who is configuring the device.
        const bool userBusy = WiFi.softAPgetStationNum() > 0 && (now - lastHit) < STA_USER_IDLE_MS;
        if (userBusy) staStateAt = now - STA_RETRY_MS + 30000;  // look again in 30 s
        else staBegin();
      }
      break;
    default:
      break;
  }
}

static String statusJson() {
  chosenIps();
  const bool linked = tank.lastRx && millis() - tank.lastRx < 25000;
  String s = "{\"role\":\"alarm\",\"mode\":\"";
  s += modeName(cfg.mode);
  s += "\",\"ap\":\"";
  s += ipBuf;
  s += "\",\"ip\":\"";
  s += modeIpBuf;
  s += "\",\"link\":";
  s += linked ? "1" : "0";
  s += ",\"pct\":";
  s += isnan(tank.pct) ? "-1" : String(tank.pct, 1);
  s += ",\"cm\":";
  s += isnan(tank.cm) ? "-1" : String(tank.cm, 1);
  s += ",\"lvl\":";
  s += tank.level ? "1" : "0";
  s += ",\"muted\":";
  s += muted ? "1" : "0";
  s += ",\"buzz\":";
  s += buzzMode;
  s += ",\"relay\":";
  s += relayMode;
  s += ",\"rlyh\":";
  s += relayHigh ? "1" : "0";
  s += ",\"out\":";
  s += relayOut ? "1" : "0";
  s += ",\"fault\":";
  s += sensorFaultActive ? "1" : "0";
  s += ",\"alarm\":";
  s += lastZone == 5 ? "2" : lastZone == 4 ? "1" : "0";  // 0 quiet, 1 echo >= cr, 2 level sensor
  s += ",\"top\":";
  s += tank.top ? "1" : "0";
  s += ",\"cr\":";
  s += String((unsigned)remote.critPct);
  s += ",\"rb\":";
  s += String((unsigned)remote.resetPct);
  s += ",\"fw\":\"" FW_VERSION "\"";
  // Identity for the Android app (finds the board by MAC, whatever IP it got).
  // Same values the UDP hello already sends: "mac" = chip Wi-Fi MAC, "lan" = W5500, "wifi" = ALARM_WIFI_MAC.
  {
    uint8_t sta[6], ap[6];
    esp_read_mac(sta, ESP_MAC_WIFI_STA);
    esp_read_mac(ap, ESP_MAC_WIFI_SOFTAP);
    char a[13], b[13], c[13], d[13];
    macToHex(sta, a);
    macToHex(ALARM_MAC, b);
    macToHex(ALARM_WIFI_MAC, c);
    macToHex(ap, d);
    s += ",\"mac\":\"";
    s += a;
    s += "\",\"lan\":\"";
    s += b;
    s += "\",\"wifi\":\"";
    s += c;
    s += "\",\"apmac\":\"";
    s += d;
    s += "\"";
    if (cfg.mode == MODE_WIFI && WiFi.status() == WL_CONNECTED) {
      s += ",\"rssi\":";
      s += WiFi.RSSI();
    }
  }
  s += "}";
  return s;
}

static void armReboot() {
  rebootAt = millis() + 400;
  if (rebootAt == 0) rebootAt = 1;
}

static EthernetClient ethClient;
static char httpBuf[2048];
static uint16_t httpLen = 0;

static void ethWrite(const String& body, const char* type, int code) {
  const char* why = code == 200 ? "OK" : code == 404 ? "Not Found" : code == 500 ? "Internal Server Error" : "Bad Request";
  ethClient.printf("HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %u\r\nConnection: close\r\nAccess-Control-Allow-Origin: *\r\n\r\n",
                   code, why, type, (unsigned)body.length());
  ethClient.print(body);
  ethClient.stop();
  httpLen = 0;
}

static String alarmPage(const char* err);

static bool ethStaticMode = false;
static uint32_t ethStaticSince = 0;

static void ethSockets() {
  UdpEth.begin(GROUP_PORT);
  ethHttp.begin();
  if (ethClient) ethClient.stop();
  httpLen = 0;
}

// LAN (redesign): DHCP first; no lease in 30 s = static 192.168.50.51, and from there
// DHCP is asked again every 2 minutes (the old code stayed static for good). A failed
// lease renewal starts DHCP again instead of keeping a dead address.
static void serviceEth() {
  if (cfg.mode != MODE_LAN) return;
  const uint32_t now = millis();
  if (ethReady) {
    if (!ethStaticMode) {
      const int mt = Ethernet.maintain();  // 1 = renew failed, 3 = rebind failed
      if (mt == 1 || mt == 3) {
        Serial.println("LAN lease lost, DHCP again");
        ethReady = false;
        dhcpStart = now;
        dhcpTry = now;
      }
    } else if (now - ethStaticSince >= 120000) {
      ethStaticSince = now;
      Serial.println("LAN: asking DHCP again");
      if (Ethernet.begin(const_cast<uint8_t*>(ALARM_MAC), 4000, 1000)) {
        ethStaticMode = false;
        Serial.printf("LAN %s\n", Ethernet.localIP().toString().c_str());
      } else {
        Ethernet.begin(const_cast<uint8_t*>(ALARM_MAC), FALLBACK_ALARM_IP, FALLBACK_DNS, FALLBACK_GATEWAY, FALLBACK_SUBNET);
      }
      ethSockets();
    }
    return;
  }
  if (!ethHw) {
    if (now < 2000) return;
    startEthHw();
    ethHw = true;
    dhcpStart = now;
    dhcpTry = now;
    Serial.println("LAN DHCP");
  }
  if (now < dhcpTry) return;
  if (now - dhcpStart < 30000) {
    if (Ethernet.begin(const_cast<uint8_t*>(ALARM_MAC), 400, 200)) {
      ethSockets();
      ethReady = true;
      ethStaticMode = false;
      Serial.printf("LAN %s\n", Ethernet.localIP().toString().c_str());
    } else dhcpTry = millis() + 8000;
    return;
  }
  Ethernet.begin(const_cast<uint8_t*>(ALARM_MAC), FALLBACK_ALARM_IP, FALLBACK_DNS, FALLBACK_GATEWAY, FALLBACK_SUBNET);
  ethSockets();
  ethReady = true;
  ethStaticMode = true;
  ethStaticSince = now;
  Serial.printf("LAN static %s (DHCP again in 2 min)\n", Ethernet.localIP().toString().c_str());
}


static void handleSave() {
  lastHit = millis();
  Field fields[40];
  memset(fields, 0, sizeof(fields));
  int n = 0;
  for (int i = 0; i < server.args() && n < 40; i++) {
    strncpy(fields[n].key, server.argName(i).c_str(), sizeof(fields[n].key) - 1);
    strncpy(fields[n].val, server.arg(i).c_str(), sizeof(fields[n].val) - 1);
    n++;
  }
  char err[80];
  if (!applyFields(cfg, false, fields, n, err, sizeof(err))) {
    server.send(400, "text/html", alarmPage(err));
    return;
  }
  saveCfg(cfg);
  server.send(200, "text/html", "<p>Saved. Rebooting into the selected mode.</p>");
  armReboot();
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
    Serial.printf("update %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Serial.printf("update begin %s\n", Update.errorString());
      return;
    }
    otaOk = true;
  } else if (up.status == UPLOAD_FILE_WRITE) {
    esp_task_wdt_reset();  // the whole upload runs inside one handleClient() call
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

static void loadRelayDrive() {
  Preferences prefs;
  if (!prefs.begin("cfg", true)) return;
  relayHigh = prefs.getUChar("rlyh", 1) ? 1 : 0;
  prefs.end();
}

static void saveRelayDrive() {
  Preferences prefs;
  if (!prefs.begin("cfg", false)) return;
  prefs.putUChar("rlyh", relayHigh);
  prefs.end();
}

static String alarmPage(const char* err) {
  chosenIps();
  return portalPage(false, cfg, ipBuf, modeIpBuf, err ? err : "", buzzMode, relayMode, relayHigh);
}

// Mute only a sounding alarm (a mute while all is quiet would silence the next real
// alarm until the level fell below the reset %). Unmute (= alarm reset) any time.
static void applyMute(const char* value) {
  if (!value || !value[0]) return;
  const bool want = (!strcmp(value, "1") || !strcmp(value, "mute")) ? true
                    : (!strcmp(value, "0") || !strcmp(value, "unmute")) ? false
                    : !strcmp(value, "toggle") ? !muted : muted;
  if (want && !muted && lastZone == 0) return;
  setMuted(want);
}

static void applyTest(const char* act) {
  if (!act) return;
  if (!strcmp(act, "buzzon")) buzzMode = 1;
  else if (!strcmp(act, "buzzoff")) buzzMode = 2;
  else if (!strcmp(act, "relayon")) relayMode = 1;
  else if (!strcmp(act, "relayoff")) relayMode = 2;
  else if (!strcmp(act, "rlyhigh")) {
    relayHigh = 1;
    saveRelayDrive();
  } else if (!strcmp(act, "rlylow")) {
    relayHigh = 0;
    saveRelayDrive();
  } else if (!strcmp(act, "auto")) {
    buzzMode = 0;
    relayMode = 0;
  }
}

static void startHttp() {
  server.on("/", HTTP_GET, []() {
    lastHit = millis();
    chosenIps();
    server.send(200, "text/html", alarmPage(""));
  });
  server.on("/test", HTTP_POST, []() {
    lastHit = millis();
    applyTest(server.hasArg("act") ? server.arg("act").c_str() : "");
    server.send(200, "text/html", alarmPage(""));
  });
  server.on("/mute", HTTP_POST, []() {
    applyMute(server.hasArg("muted") ? server.arg("muted").c_str() : nullptr);
    server.send(200, "application/json", statusJson());
  });
  server.on("/api/status", HTTP_GET, []() { server.send(200, "application/json", statusJson()); });
  server.on("/api/wifi", HTTP_GET, []() {
    lastHit = millis();
    server.send(200, "application/json", wifiListJson(server.hasArg("start")));
  });
  server.on("/save", HTTP_POST, handleSave);
  server.on("/update", HTTP_POST, handleUpdateFinish, handleUpdateUpload);
  server.on("/reset", HTTP_POST, []() {
    clearCfg();
    server.send(200, "text/html", "<p>Reset. Rebooting to the hotspot.</p>");
    armReboot();
  });
  server.enableCORS(true);
  server.begin();
}

static bool ethOta = false;
static bool ethOtaFile = false;
static bool ethOtaOk = false;
static int ethOtaLeft = 0;
static char ethMark[80];
static int ethMarkN = 0;
static uint8_t ethHold[256];
static int ethHoldN = 0;
static uint32_t ethOtaAt = 0;    // last OTA data (stall timeout)
static uint32_t ethClientAt = 0; // request start (idle client timeout)

static int findBytes(const uint8_t* b, int n, const char* pat) {
  int m = strlen(pat);
  if (m <= 0 || n < m) return -1;
  for (int i = 0; i + m <= n; i++) {
    if (!memcmp(b + i, pat, m)) return i;
  }
  return -1;
}

static void ethOtaWrite(const uint8_t* p, int n) {
  if (n <= 0 || !ethOtaOk) return;
  if (Update.write(const_cast<uint8_t*>(p), n) != (size_t)n) ethOtaOk = false;
}

static void ethOtaFinish() {
  int cut = findBytes(ethHold, ethHoldN, "\r\n--");
  if (cut < 0) cut = ethHoldN;
  ethOtaWrite(ethHold, cut);
  const bool ok = ethOtaOk && Update.end(true);
  ethOta = false;
  ethOtaFile = false;
  ethHoldN = 0;
  if (!ok) {
    Update.abort();
    ethWrite(Update.errorString(), "text/plain", 500);
    return;
  }
  ethWrite("ok", "text/plain", 200);
  armReboot();
}

static void ethOtaPushFile(const uint8_t* data, int n) {
  uint8_t mix[512];
  if (ethHoldN + n > (int)sizeof(mix)) {
    ethOtaOk = false;
    return;
  }
  memcpy(mix, ethHold, ethHoldN);
  memcpy(mix + ethHoldN, data, n);
  int total = ethHoldN + n;
  int keep = ethMarkN;
  if (keep < 8) keep = 8;
  if (keep > total) keep = total;
  ethOtaWrite(mix, total - keep);
  memcpy(ethHold, mix + total - keep, keep);
  ethHoldN = keep;
}

static void ethOtaFeed(const uint8_t* data, int n) {
  if (!ethOta || n < 0) return;
  ethOtaLeft -= n;
  int off = 0;
  if (!ethOtaFile) {
    while (off < n && ethHoldN < (int)sizeof(ethHold)) ethHold[ethHoldN++] = data[off++];
    int at = findBytes(ethHold, ethHoldN, "\r\n\r\n");
    if (at >= 0) {
      ethOtaFile = true;
      int start = at + 4;
      int rest = ethHoldN - start;
      ethHoldN = 0;
      if (rest > 0) ethOtaPushFile(ethHold + start, rest);
    } else if (ethHoldN >= (int)sizeof(ethHold)) {
      ethOtaOk = false;
    }
    if (off < n && ethOtaFile) ethOtaPushFile(data + off, n - off);
  } else {
    ethOtaPushFile(data, n);
  }
  if (ethOtaLeft <= 0) ethOtaFinish();
}

static void serviceEthOta() {
  if (!ethClient || !ethClient.connected()) {
    if (ethOtaLeft > 0) {
      Update.abort();
      ethOta = false;
      ethClient.stop();
      httpLen = 0;
    }
    return;
  }
  uint8_t buf[256];
  int got = 0;
  while (ethClient.available() && got < (int)sizeof(buf)) buf[got++] = (uint8_t)ethClient.read();
  if (got > 0) {
    ethOtaAt = millis();
    ethOtaFeed(buf, got);
  } else if (millis() - ethOtaAt > 20000) {
    Serial.println("LAN OTA stalled 20 s: aborted");
    Update.abort();
    ethOta = false;
    ethClient.stop();
    httpLen = 0;
  }
}

static bool ethStartOta(const char* headers, const uint8_t* already, int alreadyN, int contentLength) {
  const char* bpos = strstr(headers, "boundary=");
  ethMarkN = 0;
  ethMark[0] = 0;
  if (bpos) {
    bpos += 9;
    if (*bpos == '"') bpos++;
    int i = 0;
    while (*bpos && *bpos != '"' && *bpos != ';' && *bpos != '\r' && i < 60) ethMark[i++] = *bpos++;
    ethMark[i] = 0;
    char tmp[80];
    snprintf(tmp, sizeof(tmp), "\r\n--%s", ethMark);
    strncpy(ethMark, tmp, sizeof(ethMark) - 1);
    ethMark[sizeof(ethMark) - 1] = 0;
    ethMarkN = strlen(ethMark);
  }
  ethOtaOk = Update.begin(UPDATE_SIZE_UNKNOWN);
  ethOta = true;
  ethOtaAt = millis();
  ethOtaFile = bpos == nullptr;
  ethOtaLeft = contentLength;
  ethHoldN = 0;
  if (!ethOtaOk) {
    ethOta = false;
    ethWrite(Update.errorString(), "text/plain", 500);
    return false;
  }
  if (alreadyN > 0) ethOtaFeed(already, alreadyN);
  else if (ethOtaLeft <= 0) ethOtaFinish();
  return true;
}

static void serviceEthHttp() {
  if (!ethReady) return;
  if (ethOta) {
    serviceEthOta();
    return;
  }
  if (!ethClient || !ethClient.connected()) {
    EthernetClient next = ethHttp.available();
    if (!next) return;
    ethClient = next;
    httpLen = 0;
    ethClientAt = millis();
  }
  while (ethClient.available() && httpLen < sizeof(httpBuf) - 1) httpBuf[httpLen++] = (char)ethClient.read();
  httpBuf[httpLen] = 0;
  char* headEnd = strstr(httpBuf, "\r\n\r\n");
  if (!headEnd) {
    if (httpLen >= sizeof(httpBuf) - 1) ethWrite("too big", "text/plain", 400);
    else if (millis() - ethClientAt > 5000) {  // idle or half request: free the only slot
      ethClient.stop();
      httpLen = 0;
    }
    return;
  }
  int bodyAt = (int)(headEnd - httpBuf) + 4;
  const char* lenP = strstr(httpBuf, "Content-Length:");
  int need = 0;
  if (lenP && lenP < headEnd) need = atoi(lenP + 15);
  char method[8] = {0};
  char path[48] = {0};
  sscanf(httpBuf, "%7s %47s", method, path);
  char* query = strchr(path, '?');
  if (query) *query = 0;
  if (!strcmp(method, "POST") && !strcmp(path, "/update")) {
    int have = httpLen - bodyAt;
    if (have < 0) have = 0;
    const uint8_t* body = reinterpret_cast<const uint8_t*>(httpBuf + bodyAt);
    httpLen = 0;
    ethStartOta(httpBuf, body, have, need);
    return;
  }
  if (need < 0 || bodyAt + need >= (int)sizeof(httpBuf)) {
    ethWrite("too big", "text/plain", 400);
    return;
  }
  if ((int)httpLen < bodyAt + need) {
    if (millis() - ethClientAt > 5000) {
      ethClient.stop();
      httpLen = 0;
    }
    return;
  }
  httpBuf[bodyAt + need] = 0;
  const bool startScan = strstr(httpBuf, "start=1") != nullptr;
  if (!strcmp(method, "GET") && !strcmp(path, "/")) {
    chosenIps();
    ethWrite(alarmPage(""), "text/html", 200);
  } else if (!strcmp(method, "GET") && !strcmp(path, "/api/status")) {
    ethWrite(statusJson(), "application/json", 200);
  } else if (!strcmp(method, "GET") && !strcmp(path, "/api/wifi")) {
    ethWrite(wifiListJson(startScan), "application/json", 200);
  } else if (!strcmp(method, "POST") && !strcmp(path, "/mute")) {
    Field fields[4];
    int n = parseForm(httpBuf + bodyAt, fields, 4);
    applyMute(fieldGet(fields, n, "muted"));
    ethWrite(statusJson(), "application/json", 200);
  } else if (!strcmp(method, "POST") && !strcmp(path, "/test")) {
    Field fields[8];
    int n = parseForm(httpBuf + bodyAt, fields, 8);
    applyTest(fieldGet(fields, n, "act"));
    ethWrite(alarmPage(""), "text/html", 200);
  } else if (!strcmp(method, "POST") && !strcmp(path, "/reset")) {
    clearCfg();
    ethWrite("Reset. Rebooting.", "text/plain", 200);
    armReboot();
  } else if (!strcmp(method, "POST") && !strcmp(path, "/save")) {
    Field fields[40];
    int n = parseForm(httpBuf + bodyAt, fields, 40);
    char err[80];
    if (!applyFields(cfg, false, fields, n, err, sizeof(err))) {
      chosenIps();
      ethWrite(alarmPage(err), "text/html", 400);
    } else {
      saveCfg(cfg);
      ethWrite("Saved. Rebooting.", "text/plain", 200);
      armReboot();
    }
  } else {
    ethWrite("not found", "text/plain", 404);
  }
  httpLen = 0;
}

static bool sendUdp(bool wifi, IPAddress dest, const char* buf) {
  if (wifi) {
    if (!wifiUdp || !UdpWifi.beginPacket(dest, GROUP_PORT)) return false;
    UdpWifi.write(reinterpret_cast<const uint8_t*>(buf), strlen(buf));
    return UdpWifi.endPacket() == 1;
  }
  if (!ethReady || !UdpEth.beginPacket(dest, GROUP_PORT)) return false;
  UdpEth.write(reinterpret_cast<const uint8_t*>(buf), strlen(buf));
  return UdpEth.endPacket() == 1;
}

static IPAddress bcastOf(IPAddress ip, IPAddress sn) {
  IPAddress b;
  for (int i = 0; i < 4; i++) b[i] = (ip[i] & sn[i]) | (uint8_t)(~sn[i]);
  return b;
}

static void announceHello() {
  if (cfg.mode == MODE_NONE) return;
  if (!wifiUdp && !ethReady) return;
  char lan[13], wifi[13], mine[13];
  macToHex(ALARM_MAC, lan);
  macToHex(ALARM_WIFI_MAC, wifi);
  uint8_t sta[6];
  esp_read_mac(sta, ESP_MAC_WIFI_STA);
  macToHex(sta, mine);
  char buf[180];
  snprintf(buf, sizeof(buf),
           "{\"mac\":\"%s\",\"lan\":\"%s\",\"wifi\":\"%s\",\"role\":\"alarm\",\"hello\":1,\"mode\":%u}",
           mine, lan, wifi, cfg.mode);
  if (cfg.mode == MODE_WIFI && wifiUdp && staUp) {
    sendUdp(true, IPAddress(255, 255, 255, 255), buf);
    sendUdp(true, bcastOf(WiFi.localIP(), WiFi.subnetMask()), buf);
    IPAddress ip = WiFi.localIP();
    if (ip[0] == 192 && ip[1] == 168 && ip[2] == 4) sendUdp(true, TANK_AP_IP, buf);
  } else if (cfg.mode == MODE_LAN && ethReady) {
    sendUdp(false, bcastOf(Ethernet.localIP(), Ethernet.subnetMask()), buf);
    sendUdp(false, IPAddress(255, 255, 255, 255), buf);
  }
}

static void takeTank(const char* buf) {
  if (jsonFromTank(buf) && strstr(buf, "\"role\":\"tank\"") && parseStatus(buf)) everConnected = true;
}

static void pollUdp(bool wifi) {
  if (wifi && cfg.mode != MODE_WIFI) return;
  if (!wifi && cfg.mode != MODE_LAN) return;
  if (wifi && !wifiUdp) return;
  if (!wifi && !ethReady) return;
  int ps = wifi ? UdpWifi.parsePacket() : UdpEth.parsePacket();
  while (ps > 0) {
    char buf[TANK_PACKET_MAX];
    int n = wifi ? UdpWifi.read(buf, sizeof(buf) - 1) : UdpEth.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = 0;
      takeTank(buf);
    }
    ps = wifi ? UdpWifi.parsePacket() : UdpEth.parsePacket();
  }
}

static void pollConsole() {
  static char line[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    int c = Serial.read();
    if (c == '\n') {
      line[len] = 0;
      if (!strcasecmp(line, "RESET")) {
        clearCfg();
        ESP.restart();
      }
      len = 0;
    } else if (c != '\r' && len < sizeof(line) - 1) line[len++] = (char)c;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  cfgDefaults(remote);
  loadCfg(cfg);
  loadRelayDrive();
  if (cfg.mode == MODE_AP) cfg.mode = MODE_NONE;
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_MUTE, INPUT_PULLDOWN);
  pinMode(32, INPUT_PULLDOWN);
  digitalWrite(PIN_BUZZER, HIGH);
  digitalWrite(PIN_RELAY, relayHigh ? LOW : HIGH);
  Wire.begin(PIN_SDA, PIN_SCL);
  u8g2.begin();
  startRadio();
  startHttp();
  startPortal80();
  drawIpScreen();
  Serial.printf("boot %s\n", FW_VERSION);
  Serial.printf("open http://%s:%u\n", bleIp(), HTTP_PORT);
  Serial.println("touch GPIO33: hold 2s = mute a sounding alarm / alarm reset");
  {
    // Task watchdog on loop(): 15 s. Nothing in loop blocks that long (LAN DHCP retry
    // <= 5 s); the OTA upload handler feeds it per chunk.
    esp_task_wdt_config_t wc = {};
    wc.timeout_ms = 15000;
    wc.idle_core_mask = 0;
    wc.trigger_panic = true;
    esp_task_wdt_reconfigure(&wc);
    enableLoopWDT();
  }
}

void loop() {
  static uint32_t lastHello = 0;
  static uint32_t lastUi = 0;
  static bool shownSound = false;
  static float prevPct = NAN;
  const uint32_t now = millis();
  const int bootReset = pollBootReset(cfg);
  if (bootReset == 1) {
    Serial.println("BOOT 5s: settings cleared, release to restart");
    digitalWrite(PIN_BUZZER, LOW);
    delay(160);
    digitalWrite(PIN_BUZZER, HIGH);
  }
  pollConsole();
  serviceSta();
  serviceEth();
  server.handleClient();
  portal80.handleClient();
  if (dnsOn) dns.processNextRequest();
  serviceEthHttp();
  pollUdp(true);
  pollUdp(false);
  if (cfg.mode != MODE_NONE && now - lastHello >= (everConnected ? 15000 : 2000)) {
    lastHello = now;
    announceHello();
  }

  const int zone = updateZone();
  lastZone = zone;
  static bool held = false;
  static bool acted = false;
  static uint32_t downAt = 0;
  static uint32_t lastHigh = 0;
  const bool raw = digitalRead(PIN_MUTE) == HIGH || digitalRead(32) == HIGH;
  if (raw) {
    if (!held) {
      held = true;
      acted = false;
      downAt = now;
    }
    lastHigh = now;
  }
  if (held && !acted && (uint32_t)(now - downAt) >= 2000 && (uint32_t)(now - lastHigh) < 500) {
    acted = true;
    if (muted) {
      setMuted(false);
      Serial.println("alarm reset (touch)");
    } else if (zone > 0) {
      setMuted(true);
      Serial.println("mute (touch)");
    } else {
      Serial.println("touch: nothing sounding, ignored");
    }
  }
  if (held && (uint32_t)(now - lastHigh) >= 500) held = false;
  // Auto-reset (kept): a muted alarm re-arms when the level falls from >= resetPct to
  // below it, on valid data only (no fault, a real value).
  const bool goodData = !tank.fault && !isnan(tank.pct);
  if (goodData && !tank.level && !isnan(prevPct) && prevPct >= remote.resetPct && tank.pct < remote.resetPct && muted) {
    muted = false;
    Serial.println("auto reset");
  }
  if (goodData) prevPct = tank.pct;

  const uint32_t rxNow = millis();
  uint32_t age = 0xFFFFFFFFu;
  if (tank.lastRx) age = (rxNow >= tank.lastRx) ? rxNow - tank.lastRx : 0;
  const bool linked = age <= LINK_MS;
  static uint32_t unlinkAt = 0;
  if (linked) unlinkAt = 0;
  else if (everConnected && unlinkAt == 0) unlinkAt = rxNow;
  const bool showTank = everConnected && (linked || (unlinkAt && rxNow - unlinkAt < 3000));

  bool busy = false;
  const bool tone = alarmSound(now, &busy);
  bool wantBuzz = linked && tone;
  bool wantRelay = linked && zone > 0;
  if (buzzMode == 1) wantBuzz = true;
  else if (buzzMode == 2 || muted) wantBuzz = false;
  if (relayMode == 1) wantRelay = true;
  else if (relayMode == 2 || muted) wantRelay = false;
  relayOut = wantRelay ? 1 : 0;
  const bool sound = wantBuzz;
  digitalWrite(PIN_BUZZER, wantBuzz ? LOW : HIGH);
  const bool relayLevel = relayHigh ? wantRelay : !wantRelay;
  digitalWrite(PIN_RELAY, relayLevel ? HIGH : LOW);

  if (bootReset) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.setFontDirection(0);
    u8g2.drawStr(0, 28, "Settings cleared");
    u8g2.drawStr(0, 48, "Release BOOT");
    u8g2.sendBuffer();
  } else if (sound != shownSound || now - lastUi >= 250) {
    shownSound = sound;
    lastUi = now;
    if (showTank) {
      const bool levelAlarm = tank.level && linked && !muted;
      const bool borderOn = levelAlarm ? ((now / 400) % 2 == 0)
                                       : (!(linked && !muted && busy) || sound);
      drawLive(tank.pct, tank.cm, borderOn);
    } else if (everConnected && !showTank) {
      drawDisconnected();
    } else {
      drawIpScreen();
    }
  }
  blePublishIp(bleIp());
  if (rebootAt && (int32_t)(now - rebootAt) >= 0) ESP.restart();
}
