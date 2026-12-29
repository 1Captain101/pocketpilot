// O-NAVIGATION Sync — small companion firmware.
// Downloads map tiles (Z9..Z19) into /map/tiles/, places into /map/places/
// and roads into /map/roads/ over WiFi on the SD card.
#include <M5Cardputer.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "gnss.h"
#include "places.h"
#include "roads.h"

// ---------- hardware ----------
#define SD_SCK 40
#define SD_MISO 39
#define SD_MOSI 14
#define SD_CS 12
#define LORA_NSS 5
#define GPS_RX 15      // Cardputer receive <- GPS-TX
#define GPS_TX 13      // Cardputer send -> GPS-RX
#define GPS_BAUD 115200
static const int SCR_W = 240, SCR_H = 135;
static const int ZMIN = 9;

// ---------- colours (same palette as O-NAV main firmware) ----------
static const uint16_t C_BG = 0x0841;      // deep slate backdrop
static const uint16_t C_BAR = 0x10A3;     // card fill
static const uint16_t C_TEXT = 0xFFFF;
static const uint16_t C_DIM = 0x8C71;
static const uint16_t C_OK = 0x47E8;
static const uint16_t C_WARN = 0xFE60;
static const uint16_t C_BAD = 0xF8A3;
static const uint16_t C_SEL = 0x1A66;     // raised row
static const uint16_t C_MARK = 0xFEA0;    // signal yellow accent
static const uint16_t C_CYAN = 0x7DFF;
static const uint16_t C_LINE = 0x2965;
static const double PI_D = 3.14159265358979323846;
static const char *UA = "Mozilla/5.0 (Linux; Android 10) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/120.0 Mobile Safari/537.36";

// ---------- state ----------
enum SyncState { ST_HOME, ST_PLACE, ST_COORD, ST_AREA, ST_RUN, ST_DONE, ST_PACK, ST_WIFI, ST_WLIST, ST_WPASS, ST_GPS, ST_PRAD, ST_PRUN, ST_RRUN };
static volatile int state = ST_HOME;
static bool dirty = true;
static int homeSel = 0;

struct Preset { double lat, lon; char name[40]; };
static const int MAX_PRESETS = 24;
static Preset presets[MAX_PRESETS];
static int presetCount = 0;
static int placeSel = 0;
static int placeDelIdx = -1;
static uint32_t placeDelMs = 0;
// Point saved by the O-NAV app (key P): /map/sync_point.txt, "lat lon name"
static bool syncPtOk = false;
static double syncPtLat = 0, syncPtLon = 0;

static char latStr[24], lonStr[24];
static int coordField = 0;

static const float RADII[] = {1.0f, 3.0f, 5.0f, 10.0f, 20.0f};
static const int NRAD = 5;
static const char *RAD_OPTS[] = {"1km", "3km", "5km", "10km", "20km"};
static const int ZMAXS[] = {14, 15, 16, 17, 18, 19};
static const int NZMAX = 6;
static const char *ZM_OPTS[] = {"14", "15", "16", "17", "18", "19"};
static double jobLat = 0, jobLon = 0;
static char jobName[40] = "";
static int areaRow = 0, radiusIdx = 2, zIdx = 3;  // default 5 km, max Z17
static bool confirmArm = false;
static bool gpsActive = false;
static uint32_t gpsDrawMs = 0;
static void drawPrun();

// jobMode: 0 = tiles, 1 = places (Overpass)
static int jobMode = 0;
static const int PRADII[] = {1000, 2000, 3000, 5000, 10000};
static const int NPRAD = 5;
static const char *PRAD_OPTS[] = {"1km", "2km", "3km", "5km", "10km"};
// Roads: 1-3 km also saves detailed streets; 10 km saves main roads only.
// Larger areas are left out: the OpenStreetMap answer is too big for the
// device (10 km is about 16 MB, 50 km about 60 MB).
static const int RRADII[] = {1000, 3000, 10000};
static const char *RRAD_OPTS[] = {"1km", "3km", "10km"};
static const int NRRAD = 3;
static int pRadIdx = 0;
static char prunMsg[64] = "";
static uint32_t prunStartMs = 0;
static int doneMode = 0;
static uint32_t donePlaces = 0, doneKeys = 0;

static char doneTitle[40] = "";
static char doneMsg[64] = "";
static bool doneOk = true;

static bool wifiTested = false, wifiOk = false;
static char wifiInfo[64] = "";

struct Ap { char ssid[33]; int8_t rssi; bool enc; };
static const int MAX_AP = 20;
static Ap aps[MAX_AP];
static int apCount = 0, apSel = 0, apTop = 0;
static char pendSsid[33] = "";
static char passStr[64] = "";
static int passLen = 0;
static char passMsg[64] = "";

static void T(int x, int y, uint16_t c, const char *s) {
  auto &d = M5Cardputer.Display;
  d.setTextColor(c);
  d.setCursor(x, y);
  d.print(s);
}

static void titleBar(const char *s) {
  auto &d = M5Cardputer.Display;
  d.fillScreen(C_BG);
  d.fillSmoothRoundRect(4, 1, SCR_W - 8, 17, 8, C_BAR);
  d.setFont(&fonts::FreeSansBold9pt7b);
  d.setTextColor(C_MARK);
  d.setCursor(10, 2);
  d.print(s);
  d.setFont(&fonts::efontCN_12);
}

// One rounded card row. Selected rows use yellow with dark text.
static void cardRow(int y, int h, bool sel) {
  auto &d = M5Cardputer.Display;
  if (sel) {
    d.fillSmoothRoundRect(5, y, SCR_W - 10, h, 8, C_MARK);
    d.setTextColor(C_BG);
  } else {
    d.fillSmoothRoundRect(5, y, SCR_W - 10, h, 8, C_BAR);
    d.drawRoundRect(5, y, SCR_W - 10, h, 8, C_LINE);
    d.setTextColor(C_TEXT);
  }
}

static void keyChip(int x, int y, const char *k, bool sel) {
  auto &d = M5Cardputer.Display;
  d.fillSmoothRoundRect(x, y, 20, 14, 6, sel ? C_BG : C_SEL);
  d.setFont(&fonts::Font0);
  d.setTextColor(sel ? C_MARK : C_CYAN);
  d.setCursor(x + 6, y + 4);
  d.print(k);
  d.setFont(&fonts::efontCN_12);
}

static void hintLine(const char *s) {
  auto &d = M5Cardputer.Display;
  d.setFont(&fonts::Font0);
  d.setTextColor(C_DIM);
  d.setCursor(8, 123);
  d.print(s);
  d.setFont(&fonts::efontCN_12);
}

// ---------- data on SD ----------
static void loadPresets() {
  presetCount = 0;
  auto addPreset = [](double la, double lo, const char *nm) {
    if (presetCount >= MAX_PRESETS) return;
    if (la < -90 || la > 90 || lo < -180 || lo > 180) return;
    // Sync point has its own list row (Map app point), so skip it here.
    if (strcmp(nm, "Sync point") == 0) return;
    presets[presetCount].lat = la;
    presets[presetCount].lon = lo;
    snprintf(presets[presetCount].name, sizeof(presets[presetCount].name), "%s", nm[0] ? nm : "Preset");
    presetCount++;
  };
  File f = SD.open("/map/presets.txt", FILE_READ);
  if (f) {
    while (f.available() && presetCount < MAX_PRESETS) {
      String l = f.readStringUntil('\n');
      l.trim();
      if (!l.length() || l[0] == '#') continue;
      char key = 0, nm[40] = "";
      double la = 0, lo = 0;
      int z = 0;
      char buf[96];
      strncpy(buf, l.c_str(), sizeof(buf) - 1);
      buf[sizeof(buf) - 1] = 0;
      int got = sscanf(buf, "%c %lf %lf %d %39[^\n]", &key, &la, &lo, &z, nm);
      if (got < 4) continue;
      addPreset(la, lo, nm);
    }
    f.close();
  }
  // Older O-NAV builds saved presets only in /map/saved.txt (lat lon name).
  if (presetCount == 0) {
    File g = SD.open("/map/saved.txt", FILE_READ);
    if (g) {
      while (g.available() && presetCount < MAX_PRESETS) {
        String l = g.readStringUntil('\n');
        l.trim();
        if (!l.length()) continue;
        double la = 0, lo = 0;
        int pos = 0;
        char nm[40] = "";
        if (sscanf(l.c_str(), "%lf %lf %n", &la, &lo, &pos) < 2) continue;
        if (pos > 0 && l[pos]) { strncpy(nm, l.c_str() + pos, sizeof(nm) - 1); nm[sizeof(nm) - 1] = 0; }
        addPreset(la, lo, nm);
      }
      g.close();
    }
  }
}

// Remove one saved point line from a file. Handles both the O-NAV preset
// format (P lat lon zoom name) and the older saved.txt format (lat lon name).
static bool removeSavedPointLine(const char *path, double lat, double lon, const char *name) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  String tmp = String(path) + ".tmp";
  SD.remove(tmp.c_str());
  File o = SD.open(tmp.c_str(), FILE_WRITE);
  if (!o) { f.close(); return false; }
  bool removed = false;
  while (f.available()) {
    String raw = f.readStringUntil('\n');
    String l = raw;
    l.trim();
    bool match = false;
    if (!removed && l.length() && l[0] != '#') {
      double a = 0, b = 0;
      char nm[40] = "";
      bool parsed = false;
      if (l[0] == 'P') {
        int z = 0;
        parsed = sscanf(l.c_str(), "P %lf %lf %d %39[^\n]", &a, &b, &z, nm) >= 4;
      } else {
        int pos = 0;
        if (sscanf(l.c_str(), "%lf %lf %n", &a, &b, &pos) >= 2) {
          if (pos > 0 && l[pos]) { strncpy(nm, l.c_str() + pos, sizeof(nm) - 1); nm[sizeof(nm) - 1] = 0; }
          parsed = true;
        }
      }
      if (parsed) {
        bool nameOk = nm[0] ? strcmp(nm, name) == 0 : strcmp(name, "Preset") == 0;
        match = fabs(a - lat) < 1e-4 && fabs(b - lon) < 1e-4 && nameOk;
      }
    }
    if (match) removed = true;
    else o.println(raw);
  }
  f.close();
  o.close();
  if (!removed) { SD.remove(tmp.c_str()); return false; }
  SD.remove(path);
  return SD.rename(tmp.c_str(), path);
}

static void loadSyncPoint() {
  syncPtOk = false;
  File f = SD.open("/map/sync_point.txt", FILE_READ);
  if (!f) return;
  String l = f.readStringUntil('\n');
  f.close();
  double a = 0, b = 0;
  if (sscanf(l.c_str(), "%lf %lf", &a, &b) == 2 && fabs(a) <= 90 && fabs(b) <= 180) {
    syncPtLat = a;
    syncPtLon = b;
    syncPtOk = true;
  }
}

static bool loadWifi(char *ssid, char *pass, int n) {
  ssid[0] = pass[0] = 0;
  File f = SD.open("/map/wifi.txt", FILE_READ);
  if (!f) return false;
  int idx = 0;
  while (f.available() && idx < 2) {
    String l = f.readStringUntil('\n');
    l.trim();
    if (!l.length() || l[0] == '#') continue;
    if (idx == 0) { strncpy(ssid, l.c_str(), n - 1); ssid[n - 1] = 0; idx = 1; }
    else { strncpy(pass, l.c_str(), n - 1); pass[n - 1] = 0; idx = 2; }
  }
  f.close();
  return ssid[0] != 0;
}

// ---------- tile maths ----------
static void tileXY(double lat, double lon, int z, int32_t &tx, int32_t &ty) {
  double n = (double)(1u << z);
  tx = (int32_t)floor((lon + 180.0) / 360.0 * n);
  double lr = lat * PI_D / 180.0;
  double m = asinh(tan(lr));
  ty = (int32_t)floor((1.0 - m / PI_D) / 2.0 * n);
  int32_t lim = (int32_t)n - 1;
  if (tx < 0) tx = 0;
  if (tx > lim) tx = lim;
  if (ty < 0) ty = 0;
  if (ty > lim) ty = lim;
}

static void tileRange(double lat, double lon, float radiusKm, int z, int32_t &x0, int32_t &x1, int32_t &y0, int32_t &y1) {
  double dLat = radiusKm / 111.32;
  double c = cos(lat * PI_D / 180.0);
  if (c < 0.05) c = 0.05;
  double dLon = radiusKm / (111.32 * c);
  double s = lat - dLat;
  if (s < -85) s = -85;
  double n = lat + dLat;
  if (n > 85) n = 85;
  int32_t ax, ay, bx, by;
  tileXY(n, lon - dLon, z, ax, ay);
  tileXY(s, lon + dLon, z, bx, by);
  x0 = ax < bx ? ax : bx;
  x1 = ax > bx ? ax : bx;
  y0 = ay < by ? ay : by;
  y1 = ay > by ? ay : by;
}

static uint32_t countTiles(double lat, double lon, float radiusKm, int zmin, int zmax) {
  uint32_t total = 0;
  for (int z = zmin; z <= zmax; z++) {
    int32_t x0, x1, y0, y1;
    tileRange(lat, lon, radiusKm, z, x0, x1, y0, y1);
    total += (uint32_t)(x1 - x0 + 1) * (uint32_t)(y1 - y0 + 1);
  }
  return total;
}

// ---------- WiFi + tile fetch ----------
static WiFiClientSecure *g_tls = nullptr;
static HTTPClient *g_http = nullptr;

static bool saveWifi(const char *ssid, const char *pass) {
  if (!SD.exists("/map")) SD.mkdir("/map");
  File f = SD.open("/map/wifi.txt", FILE_WRITE);
  if (!f) return false;
  f.println(ssid);
  f.println(pass);
  f.close();
  return true;
}

static int connectStatus = 0;
static int scanCode = 0;
static int lastHttpCode = 0;
static volatile bool taskStop = false;

static bool connectWifiCreds(const char *ssid, const char *pass, uint32_t timeoutMs) {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.disconnect(false, true);
  delay(200);
  WiFi.begin(ssid, pass);
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    M5Cardputer.update();
    int s = (int)WiFi.status();
    if (s == WL_CONNECTED) break;
    if ((s == WL_CONNECT_FAILED || s == WL_NO_SSID_AVAIL) && millis() - t0 > 4000) break;
    delay(100);
  }
  connectStatus = (int)WiFi.status();
  if (connectStatus != WL_CONNECTED) return false;
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  return true;
}

static bool connectWifi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  char ssid[64], pass[64];
  if (!loadWifi(ssid, pass, sizeof(ssid))) return false;
  return connectWifiCreds(ssid, pass, 20000);
}

static void doScan() {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.disconnect();
  delay(200);
  int n = WiFi.scanNetworks(false, true);
  if (n < 0) {
    delay(800);
    n = WiFi.scanNetworks(false, true);
  }
  scanCode = n;
  apCount = 0;
  apSel = 0;
  apTop = 0;
  for (int i = 0; i < n && apCount < MAX_AP; i++) {
    String ss = WiFi.SSID(i);
    if (!ss.length()) continue;
    bool dup = false;
    for (int j = 0; j < apCount; j++) {
      if (strcmp(aps[j].ssid, ss.c_str()) == 0) {
        if ((int8_t)WiFi.RSSI(i) > aps[j].rssi) aps[j].rssi = (int8_t)WiFi.RSSI(i);
        dup = true;
        break;
      }
    }
    if (dup) continue;
    strncpy(aps[apCount].ssid, ss.c_str(), 32);
    aps[apCount].ssid[32] = 0;
    aps[apCount].rssi = (int8_t)WiFi.RSSI(i);
    aps[apCount].enc = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
    apCount++;
  }
  WiFi.scanDelete();
  for (int i = 0; i < apCount; i++)
    for (int j = i + 1; j < apCount; j++)
      if (aps[j].rssi > aps[i].rssi) { Ap t = aps[i]; aps[i] = aps[j]; aps[j] = t; }
}

static void resetHttp() {
  if (g_http) { g_http->end(); delete g_http; g_http = nullptr; }
  if (g_tls) { g_tls->stop(); delete g_tls; g_tls = nullptr; }
}

static bool fetchTile(int z, int32_t x, int32_t y, const char *path, uint32_t &gotBytes) {
  char tmp[64];
  snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  char url[180];
  int host = (int)((x + y) & 3);
  snprintf(url, sizeof(url), "https://mt%d.google.com/vt/lyrs=m&hl=en&gl=US&x=%ld&y=%ld&z=%d", host, (long)x, (long)y, z);
  for (int attempt = 0; attempt < 2; attempt++) {
    if (!g_tls) {
      g_tls = new WiFiClientSecure();
      if (!g_tls) { lastHttpCode = -2; return false; }
      g_tls->setInsecure();
      g_tls->setTimeout(15000);
    }
    if (!g_http) {
      g_http = new HTTPClient();
      if (!g_http) { resetHttp(); lastHttpCode = -2; return false; }
      g_http->setReuse(true);
      g_http->setTimeout(15000);
      g_http->setConnectTimeout(15000);
      g_http->setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    }
    if (!g_http->begin(*g_tls, url)) {
      lastHttpCode = -1;
      resetHttp();
      delay(200);
      continue;
    }
    g_http->setUserAgent(UA);
    g_http->addHeader("Accept", "image/png,image/*;q=0.8");
    int code = g_http->GET();
    lastHttpCode = code;
    bool ok = false;
    if (code == HTTP_CODE_OK) {
      File f = SD.open(tmp, FILE_WRITE);
      if (f) {
        int wr = g_http->writeToStream(&f);
        f.close();
        if (wr > 100) {
          File g = SD.open(tmp, FILE_READ);
          if (g) {
            uint8_t mg[4];
            uint32_t sz = g.size();
            if (g.read(mg, 4) == 4 && mg[0] == 0x89 && mg[1] == 0x50 && mg[2] == 0x4E && mg[3] == 0x47 && sz > 100) ok = true;
            g.close();
          }
          if (ok) {
            if (SD.exists(path)) SD.remove(path);
            if (SD.rename(tmp, path)) {
              gotBytes = (uint32_t)wr;
              g_http->end();
              return true;
            }
          }
        }
      }
      g_http->end();
      SD.remove(tmp);
      resetHttp();
      return false;  // got a response but bad content: do not retry the same tile
    }
    g_http->end();
    SD.remove(tmp);
    resetHttp();
    delay(250);
  }
  return false;
}

// ---------- Overpass places fetch ----------
static void urlEnc(String &out, const char *s) {
  static const char *hexdig = "0123456789ABCDEF";
  for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
    unsigned char c = *p;
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~') {
      out += (char)c;
    } else {
      out += '%';
      out += hexdig[c >> 4];
      out += hexdig[c & 15];
    }
  }
}

static void drawPrun();
static SemaphoreHandle_t drawMx = nullptr;

// Small direct HTTP GET reader. Every read has a deadline, so a stalled
// server or TLS link can never freeze the download screen forever.
static bool hasNoCase(const String &s, const char *needle) {
  String a = s, b(needle);
  a.toLowerCase();
  b.toLowerCase();
  return a.indexOf(b) >= 0;
}

static int waitRead(Client &c, uint8_t *buf, int want, uint32_t deadline) {
  while (millis() < deadline) {
    int av = c.available();
    if (av > 0) {
      int n = c.read(buf, av < want ? av : want);
      if (n > 0) return n;
    }
    if (!c.connected()) return -1;
    delay(2);
  }
  return -2;
}

static bool readExact(Client &c, uint8_t *buf, int want, uint32_t deadline) {
  int got = 0;
  while (got < want && millis() < deadline) {
    int n = waitRead(c, buf + got, want - got, deadline);
    if (n <= 0) return false;
    got += n;
  }
  return got == want;
}

static bool readLine(Client &c, String &line, uint32_t deadline) {
  line = "";
  while (millis() < deadline) {
    uint8_t b;
    if (!readExact(c, &b, 1, deadline)) return false;
    if (b == '\n') return true;
    if (b != '\r' && line.length() < 80) line += (char)b;
  }
  return false;
}

static bool overpassGet(Client &c, const char *host, const String &path, const char *tmpPath, int &codeOut) {
  String req = String("GET ") + path + " HTTP/1.1\r\nHost: " + host +
               "\r\nUser-Agent: O-NAV-offline/1.0\r\nAccept: */*\r\nConnection: close\r\n\r\n";
  c.print(req);
  uint32_t deadline = millis() + 15000;
  String line;
  if (!readLine(c, line, deadline)) { codeOut = -3; return false; }
  if (line.indexOf(" 200") < 0) {
    // Keep the numeric HTTP code when there is one.
    int sp = line.indexOf(' ');
    codeOut = sp >= 0 ? line.substring(sp + 1).toInt() : -3;
    if (codeOut == 0) codeOut = -3;
    return false;
  }
  bool chunked = false;
  long contentLen = -1;
  uint32_t hdrEnd = millis() + 10000;
  while (millis() < hdrEnd) {
    if (!readLine(c, line, hdrEnd)) { codeOut = -3; return false; }
    if (!line.length()) break;
    if (hasNoCase(line, "transfer-encoding") && hasNoCase(line, "chunked")) chunked = true;
    if (hasNoCase(line, "content-length:")) contentLen = line.substring(line.indexOf(':') + 1).toInt();
  }
  SD.remove(tmpPath);
  File f = SD.open(tmpPath, FILE_WRITE);
  if (!f) { codeOut = -5; return false; }
  // Road answers can be many megabytes (10 km of main roads is about 16 MB).
  // Use a stall timeout that resets on every new block of data, not a fixed
  // total deadline, so a slow but working link can finish.
  const uint32_t STALL_MS = 25000;
  const uint32_t HARD_MS = 15ul * 60 * 1000;
  uint32_t hardEnd = millis() + HARD_MS;
  uint32_t lastData = millis();
  uint32_t lastMsg = millis();
  auto stallEnd = [&]() -> uint32_t {
    uint32_t d = lastData + STALL_MS;
    return d < hardEnd ? d : hardEnd;
  };
  const char *recvLabel = (jobMode == 2) ? "Receiving roads" : "Receiving places";
  auto noteData = [&](long total) {
    lastData = millis();
    if (lastData - lastMsg >= 700) {
      lastMsg = lastData;
      snprintf(prunMsg, sizeof(prunMsg), "%s %.1f MB", recvLabel, total / 1048576.0);
      drawPrun();
    }
  };
  long total = 0;
  bool complete = false;
  bool writeErr = false;
  if (chunked) {
    while (millis() < hardEnd) {
      uint32_t hl = millis() + 10000;
      if (hl > hardEnd) hl = hardEnd;
      if (!readLine(c, line, hl)) break;
      line.trim();
      if (!line.length()) continue;
      long sz = strtol(line.c_str(), nullptr, 16);
      if (sz <= 0) { complete = true; break; }  // last chunk
      long left = sz;
      uint8_t buf[1024];
      bool bad = false;
      while (left > 0) {
        int want = left > (long)sizeof(buf) ? (int)sizeof(buf) : (int)left;
        int n = waitRead(c, buf, want, stallEnd());
        if (n <= 0) { bad = true; break; }
        if (f.write(buf, n) != n) { writeErr = true; bad = true; break; }
        total += n;
        left -= n;
        noteData(total);
      }
      if (bad) break;
      uint8_t crlf[2];
      if (!readExact(c, crlf, 2, stallEnd())) break;
      lastData = millis();
    }
  } else {
    uint8_t buf[1024];
    while (millis() < hardEnd) {
      long remain = contentLen >= 0 ? contentLen - total : (long)sizeof(buf);
      if (remain <= 0) { complete = true; break; }
      int want = remain > (long)sizeof(buf) ? (int)sizeof(buf) : (int)remain;
      int n = waitRead(c, buf, want, stallEnd());
      if (n == -1) { complete = contentLen < 0; break; }
      if (n <= 0) break;
      if (f.write(buf, n) != n) { writeErr = true; break; }
      total += n;
      noteData(total);
    }
  }
  f.close();
  codeOut = 200;
  bool ok = complete && !writeErr && total > 100;
  if (ok) {
    File g = SD.open(tmpPath, FILE_READ);
    if (g) {
      char ch = 0;
      g.read((uint8_t *)&ch, 1);
      g.close();
      if (ch != '{') ok = false;
    } else ok = false;
  }
  if (!ok) {
    codeOut = writeErr ? -6 : (millis() >= hardEnd ? -3 : -4);
    SD.remove(tmpPath);
  }
  return ok;
}

static bool postOverpass(const String &body, const char *tmpPath, int &codeOut) {
  // Plain HTTP mirror first (no TLS handshake), then the HTTPS main server.
  struct OvHost { const char *host; uint16_t port; bool tls; };
  static const OvHost HOSTS[] = {
      {"overpass.openstreetmap.fr", 80, false},
      {"overpass-api.de", 443, true},
  };
  bool ok = false;
  codeOut = 0;
  String path = "/api/interpreter?" + body;
  for (int hi = 0; hi < 2 && !ok; hi++) {
    if (taskStop) break;
    snprintf(prunMsg, sizeof(prunMsg), "Server %d/2, connecting...", hi + 1);
    drawPrun();
    if (!HOSTS[hi].tls) {
      WiFiClient *c = new WiFiClient();
      if (!c) { codeOut = -2; return false; }
      c->setTimeout(4000);
      bool con = c->connect(HOSTS[hi].host, HOSTS[hi].port, 8000);
      if (!con) codeOut = -1;
      else ok = overpassGet(*c, HOSTS[hi].host, path, tmpPath, codeOut);
      c->stop();
      delete c;
    } else {
      WiFiClientSecure *c = new WiFiClientSecure();
      if (!c) { codeOut = -2; return false; }
      c->setInsecure();
      c->setTimeout(4000);
      bool con = c->connect(HOSTS[hi].host, HOSTS[hi].port, 8000);
      if (!con) codeOut = -1;
      else ok = overpassGet(*c, HOSTS[hi].host, path, tmpPath, codeOut);
      c->stop();
      delete c;
    }
    if (!ok) SD.remove(tmpPath);
  }
  return ok;
}

static bool fetchOverpass(double lat, double lon, int radiusM, const char *tmpPath, int &codeOut) {
  char around[64];
  snprintf(around, sizeof(around), "around:%d,%.6f,%.6f", radiusM, lat, lon);
  String q = "[out:json][timeout:90];(";
  const char *keys[] = {"amenity", "shop", "tourism", "leisure", "railway", "public_transport", "aeroway"};
  for (const char *k : keys) {
    q += "nwr[\"name\"][\"";
    q += k;
    q += "\"](";
    q += around;
    q += ");";
  }
  q += "way[\"name\"][\"highway\"~\"^(motorway|trunk|primary|secondary|tertiary|residential|unclassified|living_street|pedestrian)$\"](";
  q += around;
  q += "););out center tags;";
  String body = "data=";
  urlEnc(body, q.c_str());
  return postOverpass(body, tmpPath, codeOut);
}

static bool fetchOverpassRoads(double lat, double lon, int radiusM, bool mainOnly, const char *tmpPath, int &codeOut) {
  char around[64];
  snprintf(around, sizeof(around), "around:%d,%.6f,%.6f", radiusM, lat, lon);
  String q = mainOnly ? "[out:json][timeout:180];way[\"highway\"~\"^(motorway|trunk|primary|secondary)$\"]("
                      : "[out:json][timeout:180];way[\"highway\"~\"^(motorway|trunk|primary|secondary|tertiary|residential|unclassified|living_street|pedestrian|footway|path|steps|cycleway|bridleway)$\"](";
  q += around;
  q += ");out geom;";
  String body = "data=";
  urlEnc(body, q.c_str());
  return postOverpass(body, tmpPath, codeOut);
}

static void addRoadIndex(double lat, double lon, int radiusM, const char *tier, const char *fileName) {
  double dLat = radiusM / 111320.0;
  double c = cos(lat * PI_D / 180.0);
  if (c < 0.05) c = 0.05;
  double dLon = radiusM / (111320.0 * c);
  double s = lat - dLat, n = lat + dLat, w = lon - dLon, e = lon + dLon;
  String keep[24];
  int kc = 0;
  File f = SD.open("/map/roads/index.txt", FILE_READ);
  if (f) {
    while (f.available() && kc < 24) {
      String l = f.readStringUntil('\n');
      l.trim();
      if (!l.length()) continue;
      if (l.indexOf(fileName) >= 0) continue;
      keep[kc++] = l;
    }
    f.close();
  }
  SD.remove("/map/roads/index.txt");
  File o = SD.open("/map/roads/index.txt", FILE_WRITE);
  if (!o) return;
  for (int i = 0; i < kc; i++) o.println(keep[i]);
  char line[140];
  snprintf(line, sizeof(line), "%.6f %.6f %.6f %.6f %s %s", s, n, w, e, tier, fileName);
  o.println(line);
  o.close();
}

// Free the WiFi buffers while the road graph is built. The graph needs about
// 150 KB of RAM and the WiFi stack holds 40-60 KB that we can use instead.
// Connect again before the next download.
static void wifiOff() {
  resetHttp();
  if (WiFi.status() == WL_CONNECTED) WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(150);
}

// Wait before a retry. The Overpass mirror asks for a longer pause on HTTP 429.
static void retryWait() {
  int secs = (lastHttpCode == 429) ? 120 : 20;
  snprintf(prunMsg, sizeof(prunMsg), "HTTP %d, wait %ds...", lastHttpCode, secs);
  drawPrun();
  for (int d = 0; d < secs * 10 && !taskStop; d++) delay(100);
}

static void roadsTask(void *arg) {
  (void)arg;
  doneMode = 2;
  donePlaces = doneKeys = 0;
  doneMsg[0] = 0;
  if (!SD.exists("/map/roads")) SD.mkdir("/map/roads");
  char slug[32];
  int sl = 0;
  for (const char *p = jobName; *p && sl < 28; p++) {
    char c = (char)tolower((unsigned char)*p);
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) slug[sl++] = c;
    else if (sl > 0 && slug[sl - 1] != '_') slug[sl++] = '_';
  }
  while (sl > 0 && slug[sl - 1] == '_') sl--;
  slug[sl] = 0;
  if (!sl) snprintf(slug, sizeof(slug), "area_%ld_%ld", (long)(jobLat * 10000), (long)(jobLon * 10000));
  char hiName[40], loName[40], hiPath[64], loPath[64];
  snprintf(hiName, sizeof(hiName), "%s_hi.bin", slug);
  snprintf(loName, sizeof(loName), "%s_lo.bin", slug);
  snprintf(hiPath, sizeof(hiPath), "/map/roads/%s", hiName);
  snprintf(loPath, sizeof(loPath), "/map/roads/%s", loName);
  int roadRad = RRADII[pRadIdx];
  bool mainOnly = roadRad > 3000;  // large areas: main roads only
  bool haveH = SD.exists(hiPath), haveL = SD.exists(loPath);
  if (haveH && haveL) {
    snprintf(doneTitle, sizeof(doneTitle), "Already saved");
    snprintf(doneMsg, sizeof(doneMsg), "Skipped: already have roads");
    doneOk = true;
    dirty = true;
    state = ST_DONE;
    vTaskDelete(NULL);
    return;
  }
  snprintf(prunMsg, sizeof(prunMsg), "Connecting WiFi...");
  drawPrun();
  if (!connectWifi()) {
    snprintf(doneTitle, sizeof(doneTitle), "WiFi failed");
    snprintf(doneMsg, sizeof(doneMsg), "Menu 4: scan+save WiFi (status %d)", connectStatus);
    doneOk = false;
    dirty = true;
    state = ST_DONE;
    vTaskDelete(NULL);
    return;
  }
  const char *tmp = "/map/roads_tmp.json";
  uint32_t nH = 0, eH = 0, nL = 0, eL = 0;
  bool okH = haveH, okL = haveL;
  bool got = false;
  // 1. detailed roads, 1 km around the point (only for 1-3 km areas)
  if (haveH) {
    // already on the card: keep it
  } else if (!mainOnly && !taskStop) {
    for (int attempt = 0; attempt < 2 && !got && !taskStop; attempt++) {
      snprintf(prunMsg, sizeof(prunMsg), "Detailed roads... try %d/2", attempt + 1);
      drawPrun();
      got = fetchOverpassRoads(jobLat, jobLon, 1000, false, tmp, lastHttpCode);
      if (!got && !taskStop) retryWait();
    }
    if (got && taskStop) { okH = false; SD.remove(tmp); }
    else if (got) {
      snprintf(prunMsg, sizeof(prunMsg), "Building detailed roads...");
      drawPrun();
      wifiOff();
      okH = buildRoadFileFromOverpass(tmp, false, hiPath, nH, eH, 35.0);
      SD.remove(tmp);
    }
  }
  // 2. major roads, larger radius
  got = false;
  if (!haveL && !taskStop) {
    snprintf(prunMsg, sizeof(prunMsg), "Connecting WiFi...");
    drawPrun();
    if (connectWifi()) {
      for (int attempt = 0; attempt < 2 && !got && !taskStop; attempt++) {
        snprintf(prunMsg, sizeof(prunMsg), "Main roads... try %d/2", attempt + 1);
        drawPrun();
        got = fetchOverpassRoads(jobLat, jobLon, roadRad, true, tmp, lastHttpCode);
        if (!got && !taskStop) retryWait();
      }
    } else {
      lastHttpCode = -1;
    }
  }
  if (got && taskStop) { okL = false; SD.remove(tmp); }
  else if (got) {
    snprintf(prunMsg, sizeof(prunMsg), "Building main roads...");
    drawPrun();
    wifiOff();
    double stepM = roadRad >= 10000 ? 150.0 : 80.0;
    okL = buildRoadFileFromOverpass(tmp, true, loPath, nL, eL, stepM);
    SD.remove(tmp);
  }
  if (okH) addRoadIndex(jobLat, jobLon, 1000, "hi", hiName);
  if (okL) addRoadIndex(jobLat, jobLon, roadRad, "lo", loName);
  doneMode = 2;
  donePlaces = nH + nL;
  doneKeys = (eH + eL) / 2;
  if (taskStop) {
    snprintf(doneTitle, sizeof(doneTitle), "Stopped");
    snprintf(doneMsg, sizeof(doneMsg), "Stopped by user");
    doneOk = false;
  } else if (okH || okL) {
    snprintf(doneTitle, sizeof(doneTitle), "Roads saved");
    if ((haveH || haveL) && nH + nL == 0)
      snprintf(doneMsg, sizeof(doneMsg), "Skipped existing roads");
    else if (haveH || haveL)
      snprintf(doneMsg, sizeof(doneMsg), "Kept old, added missing part");
    else if (okH && okL)
      snprintf(doneMsg, sizeof(doneMsg), "%.5f, %.5f", jobLat, jobLon);
    else
      snprintf(doneMsg, sizeof(doneMsg), "%s%s", "Partial: ", (okH ? "only detailed" : "only main"));
    doneOk = true;
  } else {
    snprintf(doneTitle, sizeof(doneTitle), "Roads failed");
    snprintf(doneMsg, sizeof(doneMsg), "OpenStreetMap HTTP %d or low RAM", lastHttpCode);
    doneOk = false;
  }
  wifiOff();
  dirty = true;
  state = ST_DONE;
  vTaskDelete(NULL);
}

static void startRoadsDownload() {
  lastHttpCode = 0;
  taskStop = false;
  prunStartMs = millis();
  snprintf(prunMsg, sizeof(prunMsg), "Starting...");
  state = ST_RRUN;
  dirty = false;
  if (xTaskCreate(roadsTask, "rd", 24576, nullptr, 1, nullptr) != pdPASS) {
    doneMode = 2;
    snprintf(doneTitle, sizeof(doneTitle), "Out of memory");
    snprintf(doneMsg, sizeof(doneMsg), "Cannot start road task");
    doneOk = false;
    state = ST_DONE;
    dirty = true;
  }
}

static void prunTask(void *arg) {
  (void)arg;
  doneMode = 1;
  donePlaces = doneKeys = 0;
  doneMsg[0] = 0;
  const char *tmpJson = "/map/places_tmp.json";
  if (!SD.exists("/map/places")) SD.mkdir("/map/places");
  char base[72], datPath[80], idxPath[80];
  snprintf(base, sizeof(base), "/map/places/area_%.4f_%.4f", jobLat, jobLon);
  snprintf(datPath, sizeof(datPath), "%s.dat", base);
  snprintf(idxPath, sizeof(idxPath), "%s.idx", base);
  if (SD.exists(datPath) && SD.exists(idxPath)) {
    uint32_t have = 0;
    File f = SD.open(datPath, FILE_READ);
    if (f) {
      uint8_t h[8];
      if (f.read(h, 8) == 8 && !memcmp(h, "PLC1", 4))
        have = (uint32_t)h[4] | ((uint32_t)h[5] << 8) | ((uint32_t)h[6] << 16) | ((uint32_t)h[7] << 24);
      f.close();
    }
    donePlaces = have;
    snprintf(doneTitle, sizeof(doneTitle), "Already saved");
    snprintf(doneMsg, sizeof(doneMsg), "Skipped: already have places");
    doneOk = true;
    dirty = true;
    state = ST_DONE;
    vTaskDelete(NULL);
    return;
  }
  snprintf(prunMsg, sizeof(prunMsg), "Connecting WiFi...");
  drawPrun();
  if (!connectWifi()) {
    snprintf(doneTitle, sizeof(doneTitle), "WiFi failed");
    snprintf(doneMsg, sizeof(doneMsg), "Menu 4: scan+save WiFi (status %d)", connectStatus);
    doneOk = false;
    dirty = true;
    state = ST_DONE;
    vTaskDelete(NULL);
    return;
  }
  bool got = false;
  for (int attempt = 0; attempt < 2 && !got && !taskStop; attempt++) {
    snprintf(prunMsg, sizeof(prunMsg), "Asking OpenStreetMap... try %d/2", attempt + 1);
    drawPrun();
    got = fetchOverpass(jobLat, jobLon, PRADII[pRadIdx], tmpJson, lastHttpCode);
    if (!got && !taskStop) retryWait();
  }
  if (taskStop) {
    SD.remove(tmpJson);
    snprintf(doneTitle, sizeof(doneTitle), "Stopped");
    snprintf(doneMsg, sizeof(doneMsg), "Stopped by user");
    doneOk = false;
    dirty = true;
    state = ST_DONE;
    resetHttp();
    vTaskDelete(NULL);
    return;
  }
  if (!got) {
    snprintf(doneTitle, sizeof(doneTitle), "Download failed");
    snprintf(doneMsg, sizeof(doneMsg), "OpenStreetMap HTTP %d. Try again.", lastHttpCode);
    doneOk = false;
    dirty = true;
    state = ST_DONE;
    vTaskDelete(NULL);
    return;
  }
  snprintf(prunMsg, sizeof(prunMsg), "Building place list...");
  drawPrun();
  uint32_t np = 0, nk = 0;
  bool built = buildPlacesFromOverpass(tmpJson, datPath, idxPath, np, nk);
  SD.remove(tmpJson);
  doneMode = 1;
  donePlaces = np;
  doneKeys = nk;
  if (built) {
    snprintf(doneTitle, sizeof(doneTitle), "Places saved");
    snprintf(doneMsg, sizeof(doneMsg), "%.5f, %.5f", jobLat, jobLon);
    doneOk = true;
  } else {
    snprintf(doneTitle, sizeof(doneTitle), "No places found");
    snprintf(doneMsg, sizeof(doneMsg), "Try a larger radius or WiFi.");
    doneOk = false;
  }
  resetHttp();
  if (WiFi.status() != WL_CONNECTED) WiFi.setAutoReconnect(false);
  dirty = true;
  state = ST_DONE;
  vTaskDelete(NULL);
}

static void startPlacesDownload() {
  lastHttpCode = 0;
  taskStop = false;
  prunStartMs = millis();
  snprintf(prunMsg, sizeof(prunMsg), "Starting...");
  state = ST_PRUN;
  dirty = false;
  if (xTaskCreate(prunTask, "pl", 24576, nullptr, 1, nullptr) != pdPASS) {
    doneMode = 1;
    snprintf(doneTitle, sizeof(doneTitle), "Out of memory");
    snprintf(doneMsg, sizeof(doneMsg), "Cannot start place task");
    doneOk = false;
    state = ST_DONE;
    dirty = true;
  }
}

// ---------- download job ----------
static uint32_t dlTotal = 0, dlDone = 0, dlNew = 0, dlSkip = 0, dlFail = 0, dlBytes = 0;
static int curZ = 0;

static void drawRun(bool connecting) {
  titleBar("Downloading tiles");
  auto &d = M5Cardputer.Display;
  if (connecting) {
    d.fillSmoothRoundRect(18, 48, SCR_W - 36, 34, 10, C_BAR);
    T(38, 52, C_WARN, "Connecting WiFi...");
    T(38, 68, C_DIM, "up to 25 seconds");
    return;
  }
  char s[64];
  snprintf(s, sizeof(s), "%.32s", jobName);
  T(8, 23, C_TEXT, s);
  uint32_t pct = dlTotal ? (uint32_t)((uint64_t)dlDone * 100 / dlTotal) : 0;
  snprintf(s, sizeof(s), "Z%d   %lu / %lu  (%lu%%)", curZ, (unsigned long)dlDone, (unsigned long)dlTotal, (unsigned long)pct);
  T(8, 42, C_CYAN, s);
  int bx = 8, by = 62, bw = SCR_W - 16, bh = 8;
  d.fillSmoothRoundRect(bx, by, bw, bh, 4, C_SEL);
  int fill = (int)(bw * pct / 100);
  if (fill > 0) d.fillSmoothRoundRect(bx, by, fill < bh ? bh : fill, bh, 4, C_MARK);
  snprintf(s, sizeof(s), "new %lu   skip %lu   fail %lu", (unsigned long)dlNew, (unsigned long)dlSkip, (unsigned long)dlFail);
  T(8, 80, C_OK, s);
  snprintf(s, sizeof(s), "%.1f MB   HTTP %d", dlBytes / 1048576.0, lastHttpCode);
  T(8, 96, C_DIM, s);
  hintLine("Tab: stop");
}

static bool tabPressed() {
  M5Cardputer.update();
  return M5Cardputer.Keyboard.keysState().tab;
}

static void runTask(void *arg) {
  (void)arg;
  drawRun(true);
  if (!connectWifi()) {
    snprintf(doneTitle, sizeof(doneTitle), "WiFi failed");
    snprintf(doneMsg, sizeof(doneMsg), "Menu 4: scan+save WiFi (status %d)", connectStatus);
    doneMode = 0;
    doneOk = false;
    dirty = true;
    state = ST_DONE;
    vTaskDelete(NULL);
    return;
  }
  drawRun(false);
  uint32_t lastDraw = millis();
  int failStreak = 0;
  bool stopped = false, userStop = false;
  for (int z = ZMIN; z <= ZMAXS[zIdx] && !stopped; z++) {
    curZ = z;
    int32_t x0, x1, y0, y1;
    tileRange(jobLat, jobLon, RADII[radiusIdx], z, x0, x1, y0, y1);
    for (int32_t x = x0; x <= x1 && !stopped; x++) {
      char dir[40];
      snprintf(dir, sizeof(dir), "/map/tiles/%d", z);
      if (!SD.exists(dir)) SD.mkdir(dir);
      snprintf(dir, sizeof(dir), "/map/tiles/%d/%ld", z, (long)x);
      if (!SD.exists(dir)) SD.mkdir(dir);
      for (int32_t y = y0; y <= y1; y++) {
        if (tabPressed()) { stopped = true; userStop = true; break; }
        dlDone++;
        char path[48];
        snprintf(path, sizeof(path), "/map/tiles/%d/%ld/%ld.png", z, (long)x, (long)y);
        if (SD.exists(path)) {
          dlSkip++;
          failStreak = 0;
        } else {
          uint32_t got = 0;
          if (fetchTile(z, x, y, path, got)) {
            dlNew++;
            dlBytes += got;
            failStreak = 0;
          } else {
            dlFail++;
            failStreak++;
            if (failStreak >= 10) { stopped = true; break; }
          }
          delay(25);  // be polite to the tile server
        }
        uint32_t nowMs = millis();
        if (nowMs - lastDraw > 150) {
          lastDraw = nowMs;
          drawRun(false);
        }
      }
    }
  }
  if (stopped) {
    snprintf(doneTitle, sizeof(doneTitle), "Stopped");
    if (userStop) snprintf(doneMsg, sizeof(doneMsg), "Stopped by user");
    else snprintf(doneMsg, sizeof(doneMsg), "Too many errors (last %d)", lastHttpCode);
    doneOk = false;
  } else {
    snprintf(doneTitle, sizeof(doneTitle), "Finished");
    if (dlNew == 0 && dlSkip > 0) snprintf(doneMsg, sizeof(doneMsg), "Skipped: already had tiles");
    else doneMsg[0] = 0;
    doneOk = true;
  }
  resetHttp();
  if (WiFi.status() != WL_CONNECTED) WiFi.setAutoReconnect(false);
  dirty = true;
  state = ST_DONE;
  vTaskDelete(NULL);
}

static void startDownload() {
  dlNew = dlSkip = dlFail = dlBytes = dlDone = 0;
  curZ = 0;
  lastHttpCode = 0;
  dlTotal = countTiles(jobLat, jobLon, RADII[radiusIdx], ZMIN, ZMAXS[zIdx]);
  if (!SD.exists("/map/tiles")) SD.mkdir("/map/tiles");
  state = ST_RUN;
  dirty = false;
  if (xTaskCreate(runTask, "dl", 20480, nullptr, 1, nullptr) != pdPASS) {
    snprintf(doneTitle, sizeof(doneTitle), "Out of memory");
    snprintf(doneMsg, sizeof(doneMsg), "Cannot start download task");
    doneOk = false;
    state = ST_DONE;
    dirty = true;
  }
}

// ---------- screens ----------
static void drawHome() {
  titleBar("O-NAV Sync");
  auto &d = M5Cardputer.Display;
  d.setFont(&fonts::Font0);
  d.setTextColor(C_CYAN);
  d.setCursor(SCR_W - 88, 6);
  d.print("tiles + places");
  d.setFont(&fonts::efontCN_12);
  const char *items[4] = {"Map tiles", "Places for an area", "Roads for an area", "WiFi setup"};
  const char *keys[4] = {"1", "2", "3", "4"};
  for (int i = 0; i < 4; i++) {
    int y = 23 + i * 21;
    bool sel = i == homeSel;
    cardRow(y, 19, sel);
    T(15, y + 3, C_TEXT, items[i]);
    keyChip(SCR_W - 30, y + 2, keys[i], sel);
    if (sel) {
      int cx = 15 + d.textWidth(items[i]) + 7;
      d.fillTriangle(cx, y + 6, cx, y + 13, cx + 5, y + 9, C_BG);
    }
  }
  if (!SD.exists("/map/wifi.txt")) T(8, 106, C_WARN, "No WiFi saved (press 4)");
  else {
    char ssid[64], pass[64], s[48];
    loadWifi(ssid, pass, sizeof(ssid));
    snprintf(s, sizeof(s), "WiFi: %.26s", ssid);
    T(8, 106, C_CYAN, s);
  }
  hintLine("; . select    Enter open");
}

static int placeTotal() { return (syncPtOk ? 1 : 0) + presetCount + 3; }
static int placeGpsIdx() { return syncPtOk ? 1 : 0; }
static int placeTypeIdx() { return placeGpsIdx() + presetCount + 1; }

static void drawPlace() {
  titleBar(jobMode == 2 ? "Roads area" : (jobMode == 1 ? "Places area" : "Choose area"));
  auto &d = M5Cardputer.Display;
  int total = placeTotal();
  int top = placeSel >= 5 ? placeSel - 4 : 0;
  d.fillSmoothRoundRect(5, 21, SCR_W - 10, 87, 9, C_BAR);
  d.drawRoundRect(5, 21, SCR_W - 10, 87, 9, C_LINE);
  for (int r = 0; r < 5 && top + r < total; r++) {
    int idx = top + r, y = 24 + r * 17;
    bool sel = idx == placeSel;
    if (sel) {
      d.fillSmoothRoundRect(8, y - 1, SCR_W - 16, 16, 6, C_MARK);
      d.setTextColor(C_BG);
    } else d.setTextColor(C_TEXT);
    char line[64];
    if (syncPtOk && idx == 0) snprintf(line, sizeof(line), "Map app point (%.4f,%.4f)", syncPtLat, syncPtLon);
    else if (idx == placeGpsIdx()) snprintf(line, sizeof(line), "Use my location (GPS)");
    else if (idx > placeGpsIdx() && idx < placeGpsIdx() + presetCount + 1) {
      int pi = idx - placeGpsIdx() - 1;
      snprintf(line, sizeof(line), "%.20s (%.4f,%.4f)", presets[pi].name, presets[pi].lat, presets[pi].lon);
    }
    else if (idx == placeTypeIdx()) snprintf(line, sizeof(line), "Type lat, lon");
    else snprintf(line, sizeof(line), "Back");
    T(14, y + 1, sel ? C_BG : C_TEXT, line);
  }
  char pg[24];
  snprintf(pg, sizeof(pg), "%d/%d", placeSel + 1, total);
  d.setFont(&fonts::Font0);
  d.setTextColor(C_CYAN);
  d.setCursor(SCR_W - d.textWidth(pg) - 10, 6);
  d.print(pg);
  d.setFont(&fonts::efontCN_12);
  if (placeDelIdx == placeSel && millis() - placeDelMs < 3000)
    hintLine("Press Del again to delete");
  else
    hintLine("; . select  Enter  Del:del  Tab:back");
}

static void drawGps() {
  titleBar("My location");
  auto &d = M5Cardputer.Display;
  char s[64];
  bool alive = gnss.lastByteMs && millis() - gnss.lastByteMs < 3000;
  d.fillSmoothRoundRect(6, 24, SCR_W - 12, 46, 9, C_BAR);
  d.drawRoundRect(6, 24, SCR_W - 12, 46, 9, C_LINE);
  if (gnss.fix.valid) {
    T(14, 29, C_OK, "GPS fix found");
    snprintf(s, sizeof(s), "%.5f, %.5f", gnss.fix.lat, gnss.fix.lon);
    T(14, 47, C_TEXT, s);
  } else {
    T(14, 29, C_WARN, alive ? "Getting GPS fix..." : "Waiting for GPS...");
    T(14, 47, C_DIM, alive ? "Please wait." : "Put device near a window.");
  }
  snprintf(s, sizeof(s), "sats %d   msgs %lu", gnss.visibleCount(), (unsigned long)gnss.sentences);
  T(8, 80, alive ? C_OK : C_DIM, s);
  snprintf(s, sizeof(s), "%lu baud   RX%d TX%d", (unsigned long)gnss.baud, gnss.rxPin, gnss.txPin);
  T(8, 96, C_DIM, s);
  hintLine(gnss.fix.valid ? "Enter: use   Tab: back" : "Tab: back");
}

static void gpsStart() {
  Serial1.end();
  gnss.fix.valid = false;
  gnss.sentences = 0;
  gnss.lastByteMs = 0;
  gnss.begin(Serial1, GPS_RX, GPS_TX, GPS_BAUD);
  gpsActive = true;
  gpsDrawMs = 0;
}

static void gpsStop() {
  if (!gpsActive) return;
  gpsActive = false;
  Serial1.end();
}

static void gpsTakeFix() {
  jobLat = gnss.fix.lat;
  jobLon = gnss.fix.lon;
  snprintf(jobName, sizeof(jobName), "My location");
  confirmArm = false;
  gpsStop();
  state = jobMode ? ST_PRAD : ST_AREA;
  dirty = true;
}

static int drawOpts(int x, int y, const char **opts, int n, int sel, bool active);

static void drawPrad() {
  titleBar(jobMode == 2 ? "Roads area" : "Places area");
  auto &d = M5Cardputer.Display;
  char s[64];
  d.fillSmoothRoundRect(6, 22, SCR_W - 12, 38, 9, C_BAR);
  d.drawRoundRect(6, 22, SCR_W - 12, 38, 9, C_LINE);
  snprintf(s, sizeof(s), "%.32s", jobName);
  T(14, 25, C_TEXT, s);
  snprintf(s, sizeof(s), "%.5f, %.5f", jobLat, jobLon);
  T(14, 42, C_CYAN, s);
  T(10, 70, C_DIM, jobMode == 2 ? "Radius:" : "Radius:");
  if (jobMode == 2) drawOpts(66, 70, RRAD_OPTS, NRRAD, pRadIdx, true);
  else drawOpts(66, 70, PRAD_OPTS, NPRAD, pRadIdx, true);
  if (jobMode == 2) {
    T(8, 90, C_DIM, RRADII[pRadIdx] > 3000 ? "Main roads only (motorways/A roads)" : "Detailed roads 1 km + main roads");
    T(8, 104, C_DIM, "OpenStreetMap data. Needs WiFi.");
  } else {
    T(8, 90, C_DIM, "Named shops, cafes, stations and roads");
    T(8, 104, C_DIM, "OpenStreetMap data. Needs WiFi.");
  }
  hintLine(", / change   Enter: download   Tab: back");
}

static void drawPrun() {
  if (drawMx) xSemaphoreTake(drawMx, portMAX_DELAY);
  titleBar(jobMode == 2 ? "Downloading roads" : "Downloading places");
  auto &d = M5Cardputer.Display;
  char s[64];
  snprintf(s, sizeof(s), "%.32s", jobName);
  T(8, 23, C_TEXT, s);
  snprintf(s, sizeof(s), "%.5f, %.5f", jobLat, jobLon);
  T(8, 39, C_CYAN, s);
  d.fillSmoothRoundRect(6, 60, SCR_W - 12, 26, 8, C_BAR);
  d.drawRoundRect(6, 60, SCR_W - 12, 26, 8, C_LINE);
  T(14, 66, C_WARN, prunMsg);
  snprintf(s, sizeof(s), "%lu s elapsed", (unsigned long)((millis() - prunStartMs) / 1000));
  T(8, 92, C_DIM, s);
  T(8, 104, C_DIM, "Please wait. Do not turn off.");
  hintLine(jobMode == 2 ? "Tab: stop   Saves to /map/roads/" : "Tab: stop   Saves to /map/places/");
  if (drawMx) xSemaphoreGive(drawMx);
}

static void drawCoord() {
  titleBar("Coordinates");
  auto &d = M5Cardputer.Display;
  bool a = coordField == 0, b = coordField == 1;
  d.fillSmoothRoundRect(6, 26, SCR_W - 12, 22, 8, a ? C_MARK : C_BAR);
  if (!a) d.drawRoundRect(6, 26, SCR_W - 12, 22, 8, C_LINE);
  T(12, 31, a ? C_BG : C_DIM, "Lat:");
  T(46, 31, a ? C_BG : C_TEXT, latStr);
  d.fillSmoothRoundRect(6, 52, SCR_W - 12, 22, 8, b ? C_MARK : C_BAR);
  if (!b) d.drawRoundRect(6, 52, SCR_W - 12, 22, 8, C_LINE);
  T(12, 57, b ? C_BG : C_DIM, "Lon:");
  T(46, 57, b ? C_BG : C_TEXT, lonStr);
  T(10, 86, C_DIM, "Digits, - and . only");
  hintLine(coordField == 0 ? "Enter: next (Lon)   Tab: back" : "Enter: done   Tab: back");
}

static int drawOpts(int x, int y, const char **opts, int n, int sel, bool active) {
  auto &d = M5Cardputer.Display;
  for (int i = 0; i < n; i++) {
    int w = d.textWidth(opts[i]);
    if (i == sel) {
      d.fillSmoothRoundRect(x - 3, y - 1, w + 6, 15, 6, active ? C_MARK : C_SEL);
      T(x, y, active ? C_BG : C_TEXT, opts[i]);
    } else {
      T(x, y, C_CYAN, opts[i]);
    }
    x += w + 7;
  }
  return x;
}

static void drawArea() {
  titleBar("Area & zoom");
  auto &d = M5Cardputer.Display;
  char s[64];
  snprintf(s, sizeof(s), "%.32s", jobName);
  T(8, 23, C_TEXT, s);
  snprintf(s, sizeof(s), "%.5f, %.5f", jobLat, jobLon);
  T(8, 39, C_CYAN, s);
  d.fillSmoothRoundRect(5, 55, SCR_W - 10, 20, 8, C_BAR);
  d.drawRoundRect(5, 55, SCR_W - 10, 20, 8, areaRow == 0 ? C_MARK : C_LINE);
  T(12, 59, C_DIM, "Radius:");
  drawOpts(66, 59, RAD_OPTS, NRAD, radiusIdx, areaRow == 0);
  d.fillSmoothRoundRect(5, 79, SCR_W - 10, 20, 8, C_BAR);
  d.drawRoundRect(5, 79, SCR_W - 10, 20, 8, areaRow == 1 ? C_MARK : C_LINE);
  T(12, 83, C_DIM, "Max Z:");
  drawOpts(66, 83, ZM_OPTS, NZMAX, zIdx, areaRow == 1);
  uint32_t cnt = countTiles(jobLat, jobLon, RADII[radiusIdx], ZMIN, ZMAXS[zIdx]);
  double mb = cnt * 18.0 / 1024.0;
  snprintf(s, sizeof(s), "%lu tiles, ~%.0f MB", (unsigned long)cnt, mb);
  T(8, 104, cnt > 8000 ? C_BAD : C_OK, s);
  hintLine((cnt > 8000 && !confirmArm) ? "Large! Enter again to start   Tab: back" : "Enter: download   Tab: back");
}

static void drawDone() {
  titleBar("Result");
  auto &d = M5Cardputer.Display;
  char s[64];
  if (doneMode == 1 || doneMode == 2) {
    bool roads = doneMode == 2;
    d.fillSmoothRoundRect(6, 22, SCR_W - 12, 84, 10, C_BAR);
    d.drawRoundRect(6, 22, SCR_W - 12, 84, 10, C_LINE);
    T(14, 27, doneOk ? C_OK : C_WARN, doneTitle);
    snprintf(s, sizeof(s), "%.30s", jobName);
    T(14, 44, C_TEXT, s);
    if (roads)
      snprintf(s, sizeof(s), "Nodes: %lu   Roads: %lu", (unsigned long)donePlaces, (unsigned long)doneKeys);
    else
      snprintf(s, sizeof(s), "Places: %lu   Keys: %lu", (unsigned long)donePlaces, (unsigned long)doneKeys);
    T(14, 60, C_CYAN, s);
    if (doneMsg[0]) T(14, 76, doneOk ? C_DIM : C_WARN, doneMsg);
    T(14, 92, C_DIM, roads ? "Saved in /map/roads/" : "Saved in /map/places/");
    T(8, 107, C_OK, roads ? "Restart O-NAV to route." : "Restart O-NAV: Find + Near me.");
    hintLine("Enter / Tab: menu");
    return;
  }
  d.fillSmoothRoundRect(6, 22, SCR_W - 12, 76, 10, C_BAR);
  d.drawRoundRect(6, 22, SCR_W - 12, 76, 10, C_LINE);
  T(14, 27, doneOk ? C_OK : C_WARN, doneTitle);
  snprintf(s, sizeof(s), "New tiles: %lu  (%.1f MB)", (unsigned long)dlNew, dlBytes / 1048576.0);
  T(14, 45, C_TEXT, s);
  snprintf(s, sizeof(s), "Already had: %lu", (unsigned long)dlSkip);
  T(14, 61, C_TEXT, s);
  snprintf(s, sizeof(s), "Failed: %lu  (last code %d)", (unsigned long)dlFail, lastHttpCode);
  T(14, 77, dlFail ? C_WARN : C_TEXT, s);
  if (doneMsg[0]) T(8, 104, C_WARN, doneMsg);
  hintLine("Enter / Tab: menu");
}

static void drawPack() {
  titleBar("Roads & places");
  auto &d = M5Cardputer.Display;
  d.fillSmoothRoundRect(6, 22, SCR_W - 12, 88, 10, C_BAR);
  d.drawRoundRect(6, 22, SCR_W - 12, 88, 10, C_LINE);
  T(14, 28, C_TEXT, "Pack downloads are coming next.");
  T(14, 46, C_DIM, "For now build the data on a PC:");
  T(14, 62, C_DIM, "tools/build_places.py, build_roads.py");
  T(14, 78, C_DIM, "then copy to the SD card.");
  T(14, 94, C_CYAN, "See ONAV_GUIDE.md for steps.");
  hintLine("Enter / Tab: menu");
}

static void drawWifi() {
  titleBar("WiFi setup");
  auto &d = M5Cardputer.Display;
  char ssid[64], pass[64];
  bool have = loadWifi(ssid, pass, sizeof(ssid));
  char s[80];
  d.fillSmoothRoundRect(6, 22, SCR_W - 12, 32, 9, C_BAR);
  d.drawRoundRect(6, 22, SCR_W - 12, 32, 9, C_LINE);
  if (!have) {
    T(14, 31, C_BAD, "No WiFi saved.");
  } else {
    snprintf(s, sizeof(s), "Saved: %.28s", ssid);
    T(14, 31, C_TEXT, s);
  }
  if (wifiTested) {
    if (wifiOk) T(8, 60, C_OK, wifiInfo);
    else {
      snprintf(s, sizeof(s), "Connection failed (status %d)", connectStatus);
      T(8, 60, C_BAD, s);
    }
  }
  d.fillSmoothRoundRect(6, 74, SCR_W - 12, 20, 8, C_SEL);
  d.drawRoundRect(6, 74, SCR_W - 12, 20, 8, C_LINE);
  T(14, 78, C_CYAN, "Press S or Enter: scan and pick");
  T(8, 96, C_DIM, "Pick a network, type the password,");
  T(8, 107, C_DIM, "press Enter. 2.4 GHz only.  T: test");
  hintLine("Tab: menu");
}

static void drawWlist() {
  titleBar("WiFi networks");
  auto &d = M5Cardputer.Display;
  if (apSel < apTop) apTop = apSel;
  if (apSel >= apTop + 5) apTop = apSel - 4;
  if (apCount == 0) {
    char e[40];
    snprintf(e, sizeof(e), "No networks found (scan %d).", scanCode);
    T(8, 30, C_BAD, e);
    T(8, 66, C_DIM, "Press S to scan again.");
    T(8, 82, C_DIM, "Check 2.4 GHz WiFi is on.");
  } else {
    d.fillSmoothRoundRect(5, 21, SCR_W - 10, 87, 9, C_BAR);
    d.drawRoundRect(5, 21, SCR_W - 10, 87, 9, C_LINE);
  }
  for (int r = 0; r < 5 && apTop + r < apCount; r++) {
    int idx = apTop + r, y = 24 + r * 17;
    bool sel = idx == apSel;
    if (sel) {
      d.fillSmoothRoundRect(8, y - 1, SCR_W - 16, 16, 6, C_MARK);
      d.setTextColor(C_BG);
    } else d.setTextColor(C_TEXT);
    char line[48];
    snprintf(line, sizeof(line), "%.22s", aps[idx].ssid);
    T(14, y + 1, sel ? C_BG : C_TEXT, line);
    char sig[16];
    snprintf(sig, sizeof(sig), "%s%d", aps[idx].enc ? "*" : "", (int)aps[idx].rssi);
    T(SCR_W - d.textWidth(sig) - 12, y + 1, sel ? C_BG : C_CYAN, sig);
  }
  hintLine("Enter: pick   S: scan   Tab: back");
}

static void drawWpass() {
  titleBar("WiFi password");
  auto &d = M5Cardputer.Display;
  char s[80];
  snprintf(s, sizeof(s), "%.26s", pendSsid);
  T(8, 23, C_CYAN, s);
  snprintf(s, sizeof(s), "%d/63", passLen);
  T(SCR_W - d.textWidth(s) - 10, 23, C_DIM, s);
  d.fillSmoothRoundRect(5, 42, SCR_W - 10, 22, 8, C_SEL);
  d.drawRoundRect(5, 42, SCR_W - 10, 22, 8, C_MARK);
  const int MAXV = 32;
  const char *vis = passLen > MAXV ? passStr + (passLen - MAXV) : passStr;
  T(12, 47, C_TEXT, vis);
  if (passMsg[0]) T(8, 71, C_BAD, passMsg);
  else T(8, 71, C_DIM, "Type password (shown as text).");
  T(8, 87, C_DIM, "Hold Del to erase. Empty = open net.");
  T(8, 103, C_DIM, "Shift gives CAPITALS and symbols");
  hintLine("Enter: connect   Tab: back");
}

static void render() {
  switch (state) {
    case ST_HOME: drawHome(); break;
    case ST_PLACE: drawPlace(); break;
    case ST_GPS: drawGps(); break;
    case ST_PRAD: drawPrad(); break;
    case ST_COORD: drawCoord(); break;
    case ST_AREA: drawArea(); break;
    case ST_DONE: drawDone(); break;
    case ST_PACK: drawPack(); break;
    case ST_WIFI: drawWifi(); break;
    case ST_WLIST: drawWlist(); break;
    case ST_WPASS: drawWpass(); break;
    default: break;
  }
}

// ---------- keys ----------
static void openHomeItem(int i) {
  homeSel = i;
  loadSyncPoint();
  placeDelIdx = -1;
  if (i == 0) {
    placeSel = 0;
    jobMode = 0;
    state = ST_PLACE;
  } else if (i == 1) {
    placeSel = 0;
    jobMode = 1;
    state = ST_PLACE;
  } else if (i == 2) {
    placeSel = 0;
    jobMode = 2;
    state = ST_PLACE;
  } else {
    wifiTested = false;
    titleBar("WiFi networks");
    T(8, 50, C_WARN, "Scanning...");
    T(8, 68, C_DIM, "Up to 10 seconds");
    doScan();
    state = ST_WLIST;
  }
  dirty = true;
}

static uint32_t keyPressMs = 0, keyRepMs = 0;

static void handleKeys() {
  M5Cardputer.update();
  auto &kb = M5Cardputer.Keyboard;
  bool changed = kb.isChange();
  uint32_t now = millis();
  if (!kb.isPressed()) { keyPressMs = 0; return; }
  bool repeat = false;
  if (changed || keyPressMs == 0) { keyPressMs = now; keyRepMs = now; }
  else if (now - keyPressMs > 400 && now - keyRepMs > 120) { repeat = true; keyRepMs = now; }
  else return;
  auto st = kb.keysState();
  bool enter = st.enter, tab = st.tab, del = st.del;
  const auto &w = st.word;

  if (state == ST_HOME) {
    if (enter && !repeat) { openHomeItem(homeSel); return; }
    for (char c : w) {
      if (c == ';' && homeSel > 0) { homeSel--; dirty = true; }
      else if (c == '.' && homeSel < 3) { homeSel++; dirty = true; }
      else if (c == '1' && !repeat) { openHomeItem(0); return; }
      else if (c == '2' && !repeat) { openHomeItem(1); return; }
      else if (c == '3' && !repeat) { openHomeItem(2); return; }
      else if (c == '4' && !repeat) { openHomeItem(3); return; }
    }
    return;
  }

  if (state == ST_PLACE) {
    int total = placeTotal();
    if ((tab || enter) && !repeat) {
      placeDelIdx = -1;
      if (enter && syncPtOk && placeSel == 0) {
        jobLat = syncPtLat;
        jobLon = syncPtLon;
        snprintf(jobName, sizeof(jobName), "Map point");
        confirmArm = false;
        if (jobMode == 0) { radiusIdx = 0; zIdx = NZMAX - 1; }  // 1 km, max Z19
        state = jobMode ? ST_PRAD : ST_AREA;
      } else if (enter && placeSel == placeGpsIdx()) {
        gpsStart();
        state = ST_GPS;
      } else if (enter && placeSel > placeGpsIdx() && placeSel <= placeGpsIdx() + presetCount) {
        int pi = placeSel - placeGpsIdx() - 1;
        jobLat = presets[pi].lat;
        jobLon = presets[pi].lon;
        snprintf(jobName, sizeof(jobName), "%s", presets[pi].name);
        confirmArm = false;
        state = jobMode ? ST_PRAD : ST_AREA;
      } else if (enter && placeSel == placeTypeIdx()) {
        latStr[0] = lonStr[0] = 0;
        coordField = 0;
        state = ST_COORD;
      } else {
        state = ST_HOME;
      }
      dirty = true;
      return;
    }
    if (del && !repeat) {
      bool isMapPt = syncPtOk && placeSel == 0;
      bool isPreset = placeSel > placeGpsIdx() && placeSel <= placeGpsIdx() + presetCount;
      if (isMapPt || isPreset) {
        if (placeDelIdx == placeSel && millis() - placeDelMs < 3000) {
          if (isMapPt) {
            SD.remove("/map/sync_point.txt");
            removeSavedPointLine("/map/saved.txt", syncPtLat, syncPtLon, "Sync point");
          } else {
            int pi = placeSel - placeGpsIdx() - 1;
            double la = presets[pi].lat, lo = presets[pi].lon;
            char nm[40];
            snprintf(nm, sizeof(nm), "%s", presets[pi].name);
            removeSavedPointLine("/map/presets.txt", la, lo, nm);
            removeSavedPointLine("/map/saved.txt", la, lo, nm);
          }
          loadSyncPoint();
          loadPresets();
          int nt = placeTotal();
          if (placeSel >= nt) placeSel = nt - 1;
          if (placeSel < 0) placeSel = 0;
        } else {
          placeDelIdx = placeSel;
          placeDelMs = millis();
        }
      }
      dirty = true;
      return;
    }
    for (char c : w) {
      if (c == ';' && placeSel > 0) { placeSel--; placeDelIdx = -1; }
      else if (c == '.' && placeSel < total - 1) { placeSel++; placeDelIdx = -1; }
    }
    dirty = true;
    return;
  }

  if (state == ST_GPS) {
    if (tab && !repeat) {
      gpsStop();
      state = ST_PLACE;
      dirty = true;
      return;
    }
    if (enter && !repeat && gnss.fix.valid && gnss.lastByteMs && millis() - gnss.lastByteMs < 3000) {
      gpsTakeFix();
      return;
    }
    return;
  }

  if (state == ST_COORD) {
    char *cur = coordField == 0 ? latStr : lonStr;
    if (del) {
      int n = strlen(cur);
      if (n > 0) cur[n - 1] = 0;
      else if (coordField == 1) coordField = 0;
      else state = ST_PLACE;
      dirty = true;
      return;
    }
    if (tab && !repeat) { state = ST_PLACE; dirty = true; return; }
    if (enter && !repeat) {
      if (coordField == 0) {
        if (strlen(latStr)) coordField = 1;
      } else {
        double a = 0, b = 0;
        if (sscanf(latStr, "%lf", &a) == 1 && sscanf(lonStr, "%lf", &b) == 1 && fabs(a) <= 90 && fabs(b) <= 180) {
          jobLat = a;
          jobLon = b;
          snprintf(jobName, sizeof(jobName), "%.5f, %.5f", jobLat, jobLon);
          confirmArm = false;
          state = jobMode ? ST_PRAD : ST_AREA;
        }
      }
      dirty = true;
      return;
    }
    for (char c : w) {
      if (c == ',') {
        if (coordField == 0 && strlen(latStr)) coordField = 1;
        continue;
      }
      if (isdigit((unsigned char)c) || c == '-' || c == '.') {
        int n = strlen(cur);
        if (n < 20) {
          cur[n] = c;
          cur[n + 1] = 0;
        }
      }
    }
    dirty = true;
    return;
  }

  if (state == ST_AREA) {
    if (tab && !repeat) { state = ST_PLACE; dirty = true; return; }
    if (enter && !repeat) {
      uint32_t cnt = countTiles(jobLat, jobLon, RADII[radiusIdx], ZMIN, ZMAXS[zIdx]);
      if (cnt > 8000 && !confirmArm) {
        confirmArm = true;
        dirty = true;
        return;
      }
      startDownload();
      return;
    }
    for (char c : w) {
      if (c == ';') { areaRow = 0; confirmArm = false; }
      else if (c == '.') { areaRow = 1; confirmArm = false; }
      else if (c == ',') {
        if (areaRow == 0) { if (radiusIdx > 0) radiusIdx--; }
        else { if (zIdx > 0) zIdx--; }
        confirmArm = false;
      } else if (c == '/') {
        if (areaRow == 0) { if (radiusIdx < NRAD - 1) radiusIdx++; }
        else { if (zIdx < NZMAX - 1) zIdx++; }
        confirmArm = false;
      }
    }
    dirty = true;
    return;
  }

  if (state == ST_DONE || state == ST_PACK) {
    if ((enter || tab) && !repeat) { doneMode = 0; state = ST_HOME; dirty = true; }
    return;
  }

  if (state == ST_PRAD) {
    if (tab && !repeat) { state = ST_PLACE; dirty = true; return; }
    if (enter && !repeat) { if (jobMode == 2) startRoadsDownload(); else startPlacesDownload(); return; }
    int nopt = jobMode == 2 ? NRRAD : NPRAD;
    for (char c : w) {
      if (c == ',' && pRadIdx > 0) pRadIdx--;
      else if (c == '/' && pRadIdx < nopt - 1) pRadIdx++;
    }
    dirty = true;
    return;
  }

  if (state == ST_WIFI) {
    if (tab && !repeat) { state = ST_HOME; dirty = true; return; }
    if (enter && !repeat) {
      titleBar("WiFi networks");
      T(8, 50, C_WARN, "Scanning...");
      T(8, 68, C_DIM, "Up to 10 seconds");
      doScan();
      state = ST_WLIST;
      dirty = true;
      return;
    }
    for (char c : w) {
      if (c == 't' || c == 'T') {
        if (!repeat) {
          wifiTested = false;
          render();
          bool ok = connectWifi();
          wifiTested = true;
          wifiOk = ok;
          if (ok) snprintf(wifiInfo, sizeof(wifiInfo), "Connected %d dBm", (int)WiFi.RSSI());
          dirty = true;
          return;
        }
      }
      if ((c == 's' || c == 'S') && !repeat) {
        titleBar("WiFi networks");
        T(8, 50, C_WARN, "Scanning...");
        T(8, 68, C_DIM, "Up to 10 seconds");
        doScan();
        state = ST_WLIST;
        dirty = true;
        return;
      }
    }
    return;
  }

  if (state == ST_WLIST) {
    if (tab && !repeat) { state = ST_WIFI; dirty = true; return; }
    if (enter && !repeat) {
      if (apCount > 0) {
        strncpy(pendSsid, aps[apSel].ssid, 32);
        pendSsid[32] = 0;
        passLen = 0;
        passStr[0] = 0;
        passMsg[0] = 0;
        if (!aps[apSel].enc) {
          titleBar("WiFi");
          T(8, 50, C_WARN, "Connecting...");
          wifiTested = true;
          wifiOk = connectWifiCreds(pendSsid, "", 15000);
          if (wifiOk) {
            saveWifi(pendSsid, "");
            snprintf(wifiInfo, sizeof(wifiInfo), "Connected %d dBm", (int)WiFi.RSSI());
          }
          state = ST_WIFI;
        } else {
          state = ST_WPASS;
        }
        dirty = true;
      }
      return;
    }
    for (char c : w) {
      if ((c == 's' || c == 'S') && !repeat) {
        titleBar("WiFi networks");
        T(8, 50, C_WARN, "Scanning...");
        doScan();
        dirty = true;
        return;
      } else if (c == ';' && apSel > 0) apSel--;
      else if (c == '.' && apSel < apCount - 1) apSel++;
    }
    dirty = true;
    return;
  }

  if (state == ST_WPASS) {
    if (tab && !repeat) { state = ST_WLIST; dirty = true; return; }
    if (del) {
      if (passLen > 0) { passLen--; passStr[passLen] = 0; passMsg[0] = 0; }
      dirty = true;
      return;
    }
    if (enter && !repeat) {
      titleBar("WiFi password");
      T(8, 50, C_WARN, "Connecting...");
      T(8, 68, C_DIM, "Up to 25 seconds");
      wifiOk = connectWifiCreds(pendSsid, passStr, 25000);
      wifiTested = true;
      if (wifiOk) {
        if (!saveWifi(pendSsid, passStr)) snprintf(passMsg, sizeof(passMsg), "Connected, but cannot write wifi.txt");
        snprintf(wifiInfo, sizeof(wifiInfo), "Connected %d dBm", (int)WiFi.RSSI());
        state = ST_WIFI;
      } else {
        snprintf(passMsg, sizeof(passMsg), "Failed (status %d). Check password.", connectStatus);
        state = ST_WPASS;
      }
      dirty = true;
      return;
    }
    for (char c : w) {
      if (c >= 32 && c < 127 && passLen < 63) {
        passStr[passLen++] = c;
        passStr[passLen] = 0;
        passMsg[0] = 0;
      }
    }
    dirty = true;
    return;
  }
}

void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  M5Cardputer.Display.setRotation(1);
  if (M5Cardputer.Display.width() < M5Cardputer.Display.height()) M5Cardputer.Display.setRotation(0);
  M5Cardputer.Display.setBrightness(120);
  M5Cardputer.Display.setFont(&fonts::efontCN_12);
  M5Cardputer.Display.fillScreen(0x0000);

  pinMode(LORA_NSS, OUTPUT);
  digitalWrite(LORA_NSS, HIGH);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  static const uint32_t FQ[] = {20000000, 10000000, 4000000};
  bool ok = false;
  for (uint32_t fq : FQ) {
    ok = SD.begin(SD_CS, SPI, fq, "/sd", 8);
    if (ok) break;
    SD.end();
    delay(100);
  }
  if (!ok) {
    auto &d = M5Cardputer.Display;
    d.fillScreen(C_BG);
    d.setTextColor(C_BAD);
    d.setCursor(8, 40);
    d.print("No SD card. Insert card and restart.");
    while (true) delay(1000);
  }
  drawMx = xSemaphoreCreateMutex();
  loadPresets();
  dirty = true;
}

void loop() {
  if (state == ST_RUN || state == ST_PRUN || state == ST_RRUN) {
    if (state != ST_RUN && tabPressed()) taskStop = true;
    if (state != ST_RUN) {
      static uint32_t lastPrunDraw = 0;
      if (millis() - lastPrunDraw > 500) {
        lastPrunDraw = millis();
        drawPrun();  // keep the elapsed timer alive during network waits
      }
    }
    delay(20);
    return;
  }
  if (gpsActive) {
    gnss.poll();
    gnss.autoDetectTick();
    if (state == ST_GPS) {
      if (gnss.fix.valid && (int32_t)(millis() - gnss.fix.fixMillis) < 5000) {
        gpsTakeFix();
      } else if (millis() - gpsDrawMs > 300) {
        gpsDrawMs = millis();
        dirty = true;
      }
    }
  }
  handleKeys();
  if (dirty) {
    render();
    dirty = false;
  }
  delay(20);
}
