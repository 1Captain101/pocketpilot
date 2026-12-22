#include <queue>
#include <algorithm>
static const int PAGE_COORD = 5;
// O-NAVIGATION — Cardputer Adv offline GPS map
// Zoomed out: flat 2D vector atlas (Natural Earth lines built into flash).
// Zoomed in: offline SD map tiles (missing tiles upscale from parent, no blank screen).
#include <M5Cardputer.h>
#include <SD.h>
#include <SPI.h>
#include "geo.h"
#include "gnss.h"
#include "maprender.h"
#include "atlas_data.h"
#include "search.h"
#include "motion.h"

// English-only UI.
#define IS_EN 1


#define SD_SCK 40
#define SD_MISO 39
#define SD_MOSI 14
#define SD_CS 12
#define LORA_NSS 5
#define GPS_RX 15
#define GPS_TX 13
#define GPS_BAUD 115200


static const int SCR_W = 240;
static const int TOP_H = 13;
static const int MAP_H = 110;
static const int BOT_H = 12;

M5Canvas topBar(&M5Cardputer.Display);
M5Canvas view(&M5Cardputer.Display);
M5Canvas botBar(&M5Cardputer.Display);


// level 0~3: flat vector 2D atlas (world -> region); level 4~21: map tiles z = level-2.
static const int GLOBE_LEVELS = 4;
static const int MAX_LEVEL = 21;
static inline bool isGlobe(int lv) { return lv < GLOBE_LEVELS; }
static inline int mapZ(int lv) { return lv - 2; }
// Visible longitude width at each atlas level, in centidegrees.
// Level 0 is the full world (360 x 180); level 3 matches street tile Z2 (~84 x 42).
static const int32_t ATLAS_LON_CD[] = {36000, 20000, 12000, 8400};
static inline int32_t atlasLonRange(int lv) {
  if (lv < 0) lv = 0;
  if (lv >= GLOBE_LEVELS) lv = GLOBE_LEVELS - 1;
  return ATLAS_LON_CD[lv];
}
static inline int32_t atlasLatRange(int lv) { return atlasLonRange(lv) / 2; }





static double vLat = 20.0, vLon = 0.0;
static int vLevel = 0;
static bool follow = true;
static MotionFusion motion;  // GPS + IMU fusion (heading, speed, short dead reckoning)
static int8_t destSide = 0;  // destination side of final road: -1 left, +1 right, 0 none/ahead
static bool dirMode = false;
static int page = 0;
static const int PAGES = 4;
static const int PAGE_SEARCH = 4;
static const int PAGE_HOME = 6;
static const int PAGE_SAVED = 9;
static int homeSel = 0;
static int mapCard = 0;      // map action card: 0 closed, 1 open
static int mapCardSel = 0;
static double cardLat = 0, cardLon = 0;
static char cardName[48] = "";
static int savedPageSel = 0;
static int savedPageTop = 0;
static bool searchRoute = false;
static int searchReturnPage = 0;
static bool coordForRoute = false;


static bool placesOk = false;
static char sQuery[32] = "";
static PlaceRec sRes[20];
static int sCount = 0, sSel = 0, sTop = 0;
static bool sPending = false, sSearched = false, sNearby = false;
static uint32_t sTypedMs = 0;
// Last Near me list. Reopening Near me from the same spot for 3 minutes
// reuses it, so the SD card is not read again for the same answer.
static PlaceRec nearCache[20];
static int nearCacheN = 0;
static double nearCacheLat = 1e9, nearCacheLon = 1e9;
static uint32_t nearCacheAt = 0;

static const uint32_t SLEEP_OPTS[] = {30000, 60000, 120000, 300000, 0};
static const char *SLEEP_NAMES[] = {"30s", "1 min", "2 min", "5 min", "Never"};
static int sleepIdx = 4;  // default: Never (D on Settings page changes this)

static int nightMode = 2;
static const char *NIGHT_NAMES[] = {"Day", "Night", "Auto"};
static bool darkNow = false;
static bool voiceOn = true;  // voice prompts from /map/voice/ (works in map and R mode)
static bool voiceKick = false;  // speak the first instruction right after a route is planned
// ETA mode: 0 walk, 1 cycle, 2 drive (key E)
static int etaMode = 0;
static int activeRouteMode = -1;  // travel mode that built activeRoute (-1 unknown)
static const float ETA_MPH[] = {3.0f, 10.0f, 20.0f};  // UK: walk, cycle, drive (city)
static const float ETA_KMH_METRIC[] = {5.0f, 15.0f, 30.0f};
static bool ukUnits = true;  // true: miles, yards, mph. false: km, m, km/h (key U)
static int volIdx = 4;  // speaker volume step 0..4 (key M), default Max
static const uint8_t VOL_LEVELS[] = {100, 150, 200, 230, 255};
static const char *VOL_NAMES[] = {"Min", "Low", "Mid", "High", "Max"};
static const char *ETA_NAMES[] = {"Walk", "Cycle", "Drive"};
static bool voiceHaveClips();
static void playRerouteVoice();
static void showBusy(const char *title, const char *sub);
static int voiceClipCount();
static const char *voiceDirName();
static uint8_t *voiceBuf = nullptr;
static size_t voiceBufCap = 0;  // reusable voice buffer, freed before routing
static int voiceLastKind = -1, voiceLastBucket = -1, voiceLastTurn = -1;
static bool voiceAlmost = false;
static uint32_t voiceLastMs = 0;
static int voiceEtaNext = -1;  // next minute mark for the spoken ETA; 0 = say now, -1 = done
static bool voiceEtaForce = false;  // tap-to-repeat: allow ETA next to a turn
static char voiceErr[40] = "";
static bool screenOff = false;
static bool peekActive = false;      // dim screen wake 50 m before a maneuver
static uint32_t peekUntilMs = 0;
static bool swallowKey = false;
static uint32_t lastKeyMs = 0;
static char toast[48] = "";
static bool modeReplanPending = false;
static uint32_t modeReplanDue = 0;
static uint32_t toastUntil = 0;
static bool barsDirty = false;


static bool homeValid = false;
static double homeLat = 0, homeLon = 0;
static uint32_t homeArmMs = 0;
// Work (double click Go button)
static bool workValid = false;
static double workLat = 0, workLon = 0;
static uint32_t workArmMs = 0;
static const uint16_t C_HOME = 0xFC60;


static bool pinValid = false;
static double pinLat = 0, pinLon = 0;
static char pinName[64] = "";
static bool sdOk = false, tilesOk = false;
static uint32_t sdFreq = 0;
static int brightIdx = 2;
static const uint8_t BRIGHT[] = {30, 80, 150, 255};
static const char *BRIGHT_NAMES[] = {"Dim", "Low", "Mid", "Bright"};
static bool haveLast = false;
static double lastLat = 0, lastLon = 0;
static bool dirty = true;
static void showToast(const char *t) {
  strncpy(toast, t, sizeof(toast) - 1);
  toast[sizeof(toast) - 1] = 0;
  toastUntil = millis() + 2000;
  dirty = true;        // repaint the page at once
  barsDirty = true;    // and the status bars, so a key press always shows
}
static uint32_t deferUntil = 0;
static const uint32_t SETTLE_MS = 250;
static uint32_t lastViewDraw = 0, lastBarDraw = 0, lastSave = 0;


struct GcjBox { int zmin; double s, n, w, e; };
static GcjBox gcjBoxes[8];
static int gcjCount = 0;


struct TrailPt { float lat, lon; };
static bool trailOn = false;  // breadcrumb trail off by default (T key)
static const int TRAIL_N = 600;
static TrailPt trail[TRAIL_N];
static int trailHead = 0, trailCnt = 0;
static uint32_t lastTrailMs = 0;


static const uint16_t C_BAR = 0x10A2;
static const uint16_t C_TEXT = 0xFFFF;
static const uint16_t C_DIM = 0x8C71;
static const uint16_t C_OK = 0x47E8;
static const uint16_t C_WARN = 0xFE60;
static const uint16_t C_BAD = 0xF8A3;
static const uint16_t C_ME = 0xF800;
static const uint16_t C_TRAIL = 0xF81F;

// Garmin-style dark UI palette: deep slate, soft cards, one bright accent.
static const uint16_t H_BG = 0x0841;      // deep slate backdrop
static const uint16_t H_PANEL = 0x10A3;   // card fill
static const uint16_t H_PANEL2 = 0x1A66;  // raised row
static const uint16_t H_LINE = 0x2965;    // soft border
static const uint16_t H_ACCENT = 0xFEA0;  // signal yellow
static const uint16_t H_CYAN = 0x7DFF;    // soft cyan
static const uint16_t H_TEXT = 0xFFFF;
static const uint16_t H_DIM = 0x8C71;
static const uint16_t H_OK = 0x47E8;
static const uint16_t H_WARN = 0xFE60;
// Extra accent colours: a small, controlled range so each screen has its own tone.
static const uint16_t H_SUBTLE = 0x63D2;  // blue-grey secondary text
static const uint16_t H_MINT = 0x56F4;    // gentle green
static const uint16_t H_ORANGE = 0xFCA7;  // warm orange
static const uint16_t H_BLUE = 0x6DBF;    // clear sky blue
static const uint16_t H_VIOLET = 0xACBF;  // soft violet
static const uint16_t H_ROSE = 0xFB71;    // muted rose

static void drawHeader(const char *title) {
  // Flat, quiet title line with a hairline rule: clean and official.
  view.fillRect(0, 0, SCR_W, 18, H_BG);
  view.setFont(&fonts::FreeSansBold9pt7b);
  view.setTextColor(H_TEXT);
  view.setCursor(10, 1);
  view.print(title);
  view.setFont(&fonts::Font0);
  view.fillRect(10, 17, SCR_W - 20, 1, H_LINE);
}


static bool gcjActive(double lat, double lon, int z) {
  if (geo::outOfChina(lat, lon)) return false;
  for (int i = 0; i < gcjCount; i++) {
    const GcjBox &b = gcjBoxes[i];
    if (z >= b.zmin && lat >= b.s && lat <= b.n && lon >= b.w && lon <= b.e) return true;
  }
  return false;
}

static void toDisp(double lat, double lon, int z, double &dl, double &dn) {
  if (gcjActive(lat, lon, z)) geo::wgs2gcj(lat, lon, dl, dn);
  else { dl = lat; dn = lon; }
}

static bool havePos(double &lat, double &lon) {
  if (motion.poseValid()) { lat = motion.lat(); lon = motion.lon(); return true; }
  if (gnss.fix.valid) { lat = gnss.fix.lat; lon = gnss.fix.lon; return true; }
  if (haveLast) { lat = lastLat; lon = lastLon; return true; }
  return false;
}

static void loadGcj() {
  gcjCount = 0;
  File f = SD.open("/map/gcj.txt", FILE_READ);
  if (!f) return;
  while (f.available() && gcjCount < 8) {
    String l = f.readStringUntil('\n');
    l.trim();
    if (!l.length() || l[0] == '#') continue;
    GcjBox b;
    int zmax;
    if (sscanf(l.c_str(), "%d %d %lf %lf %lf %lf", &b.zmin, &zmax, &b.s, &b.n, &b.w, &b.e) == 6) gcjBoxes[gcjCount++] = b;
  }
  f.close();
}

static void loadLast() {
  File f = SD.open("/map/last.txt", FILE_READ);
  if (!f) return;
  String l = f.readStringUntil('\n');
  f.close();
  double a, b;
  if (sscanf(l.c_str(), "%lf %lf", &a, &b) == 2 && fabs(a) <= 90 && fabs(b) <= 180) {
    haveLast = true; lastLat = a; lastLon = b;
    vLat = a; vLon = b;
  }
}

static void saveLast() {
  if (!sdOk || !gnss.fix.valid) return;
  File f = SD.open("/map/last.txt", FILE_WRITE);
  if (!f) return;
  f.printf("%.6f %.6f\n", gnss.fix.lat, gnss.fix.lon);
  f.close();
  haveLast = true; lastLat = gnss.fix.lat; lastLon = gnss.fix.lon;
}


static bool sunIsDown() {
  int y, mo, d, h, mi, sc;
  double la, lo;
  if (!gnss.utcNow(y, mo, d, h, mi, sc) || !havePos(la, lo)) return false;
  static const int cum[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
  int N = cum[mo - 1] + d;
  bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
  if (leap && mo > 2) N++;
  double decl = -23.44 * cos(2.0 * geo::PI_D / 365.0 * (N + 10));
  double hours = h + mi / 60.0 + sc / 3600.0;
  double sunLon = (12.0 - hours) * 15.0;
  double sinEl = sin(geo::d2r(la)) * sin(geo::d2r(decl)) +
                cos(geo::d2r(la)) * cos(geo::d2r(decl)) * cos(geo::d2r(lo - sunLon));
  return sinEl < -0.035;
}

static void updateDark() {
  bool want = nightMode == 1 || (nightMode == 2 && sunIsDown());
  if (want != darkNow) {
    darkNow = want;
    mapRenderer.dark = want;
    dirty = true;
  }
}

static void loadSettings() {
  File f = SD.open("/map/settings.txt", FILE_READ);
  if (!f) return;
  String l = f.readStringUntil('\n');
  f.close();
  int a, b, c = 2, d = 1, e = 0, g = 1, h = 4, ti = 0, hu = 0;
  if (sscanf(l.c_str(), "%d %d %d %d %d %d %d %d %d", &a, &b, &c, &d, &e, &g, &h, &ti, &hu) >= 2) {
    if (a >= 0 && a < 4) brightIdx = a;
    if (b >= 0 && b < 5) sleepIdx = b;
    if (c >= 0 && c < 3) nightMode = c;
    if (d >= 0 && d <= 1) voiceOn = d != 0;
    if (e >= 0 && e < 3) etaMode = e;
    if (g >= 0 && g <= 1) ukUnits = g != 0;
    if (h >= 0 && h < 5) volIdx = h;
    if (ti >= 0 && ti <= 1) trailOn = ti != 0;
    (void)hu;  // heading-up was removed; keep reading old 9-field files
    if (!trailOn) { trailCnt = 0; trailHead = 0; }
  }
}

static void saveSettings() {
  if (!sdOk) return;
  File f = SD.open("/map/settings.txt", FILE_WRITE);
  if (!f) return;
  f.printf("%d %d %d %d %d %d %d %d 0\n", brightIdx, sleepIdx, nightMode, voiceOn ? 1 : 0, etaMode, ukUnits ? 1 : 0, volIdx, trailOn ? 1 : 0);
  f.close();
}

struct Waypoint { double lat, lon; char name[32]; };
static std::vector<Waypoint> waypoints, savedLocs, recents;
static int wptSel = 0, savedSel = 0, coordMode = 0, coordField = 0;
static bool savedRenaming = false;
static char savedRenameBuf[32] = "";
static char coordLatStr[24] = "", coordLonStr[24] = "";
struct RoutePt { float lat, lon; uint8_t xing, cls; };  // xing=1: real junction node; cls: road class of the edge into this point
static std::vector<RoutePt> activeRoute;
static double activeRouteKm = 0.0, lastRouteLat = 1e9, lastRouteLon = 1e9;
// Trip data for the arrival summary (distance and moving time from GPS).
static double tripDistM = 0.0, tripLastLat = 0.0, tripLastLon = 0.0;
static uint32_t tripMoveMs = 0, tripLastFixMs = 0;
static void resetTrip() { tripDistM = 0.0; tripMoveMs = 0; tripLastFixMs = 0; }
static bool activeRouteIsStreet = false;
static int navProgSeg = 0;  // last matched route segment (moves forward only)
static std::vector<uint32_t> routeLegEnds;  // activeRoute index of each stop
static double replanNextM = 0.0;  // re-plan remaining route when closer (20/10/5 km)
static uint32_t offRouteHoldMs = 0;  // ignore brief off-route after a new plan
static int navBeepTurnId = -1;  // last turn node seen, for the turn-done beep
static const char *routeFailReason = "No road file";
static bool pickForWpt = false;

// Road areas from /map/roads/index.txt and country packs under /map/packs.
// index line: south north west east tier(hi|lo) filename
// A pack is a folder /map/packs/<id>/ with index.txt and its .bin files.
struct RoadFile { double s, n, w, e; char tier[4]; char path[80]; };
static RoadFile roadFiles[16];
static int roadFileCount = 0;
static void addRoadIndexFile(const char *dirPath, const char *idxPath) {
  File f = SD.open(idxPath, FILE_READ);
  if (!f) return;
  while (f.available() && roadFileCount < 16) {
    String l = f.readStringUntil('\n');
    l.trim();
    if (!l.length() || l[0] == '#') continue;
    RoadFile rf;
    char tier[8], name[40];
    if (sscanf(l.c_str(), "%lf %lf %lf %lf %7s %39s", &rf.s, &rf.n, &rf.w, &rf.e, tier, name) == 6) {
      strncpy(rf.tier, tier, sizeof(rf.tier) - 1);
      rf.tier[sizeof(rf.tier) - 1] = 0;
      if (name[0] == '/') snprintf(rf.path, sizeof(rf.path), "%s", name);
      else snprintf(rf.path, sizeof(rf.path), "%s/%s", dirPath, name);
      if (!SD.exists(rf.path)) continue;
      roadFiles[roadFileCount++] = rf;
    }
  }
  f.close();
}
static void loadRoadIndex() {
  roadFileCount = 0;
  addRoadIndexFile("/map/roads", "/map/roads/index.txt");
  File dir = SD.open("/map/packs");
  if (!dir) return;
  if (!dir.isDirectory()) { dir.close(); return; }
  while (roadFileCount < 16) {
    File e = dir.openNextFile();
    if (!e) break;
    if (e.isDirectory()) {
      const char *nm = e.name();
      const char *base = strrchr(nm, '/');
      base = base ? base + 1 : nm;
      char dir[80], path[96];
      snprintf(dir, sizeof(dir), "/map/packs/%s", base);
      snprintf(path, sizeof(path), "%s/index.txt", dir);
      addRoadIndexFile(dir, path);
    }
    e.close();
  }
  dir.close();
  // Prefer the smallest covering pack (London before the whole UK) so local
  // routes read fewer nodes.
  for (int i = 1; i < roadFileCount; i++) {
    RoadFile key = roadFiles[i];
    double ka = (key.n - key.s) * (key.e - key.w);
    int j = i - 1;
    while (j >= 0) {
      double ja = (roadFiles[j].n - roadFiles[j].s) * (roadFiles[j].e - roadFiles[j].w);
      if (ja <= ka) break;
      roadFiles[j + 1] = roadFiles[j];
      j--;
    }
    roadFiles[j + 1] = key;
  }
}

// Pick a downloaded road file or pack file for this tier that covers both ends.
static const char *pickRoadFileTier(const char *want, double lat1, double lon1, double lat2, double lon2) {
  for (int i = 0; i < roadFileCount; i++) {
    const RoadFile &r = roadFiles[i];
    if (strcmp(r.tier, want) != 0) continue;
    bool in1 = lat1 >= r.s && lat1 <= r.n && lon1 >= r.w && lon1 <= r.e;
    bool in2 = lat2 >= r.s && lat2 <= r.n && lon2 >= r.w && lon2 <= r.e;
    if (!in1 || !in2) continue;
    return r.path;
  }
  return nullptr;
}
static const char *pickRoadFile(bool hiTier, double lat1, double lon1, double lat2, double lon2) {
  return pickRoadFileTier(hiTier ? "hi" : "lo", lat1, lon1, lat2, lon2);
}
struct RoadNode { float lat, lon; uint32_t edgeOff; uint16_t edgeCnt, pad; };
struct RoadEdge { uint32_t to; uint16_t distM, pad; };
static void saveWpts() {
  if (!sdOk) return;
  File f = SD.open("/map/waypoints.txt", FILE_WRITE);
  if (f) { for (const auto &w : waypoints) f.printf("%.7f %.7f %s\n", w.lat, w.lon, w.name); f.close(); }
  File fs = SD.open("/map/saved.txt", FILE_WRITE);
  if (fs) { for (const auto &w : savedLocs) fs.printf("%.7f %.7f %s\n", w.lat, w.lon, w.name); fs.close(); }
}
static void loadWpts() {
  if (!sdOk) return;
  auto rd = [](const char *p, std::vector<Waypoint> &v, const char *pfx) {
    File f = SD.open(p, FILE_READ); if (!f) return; v.clear();
    while (f.available()) {
      String l = f.readStringUntil('\n'); l.trim(); double a = 0, b = 0; int pos = 0;
      if (sscanf(l.c_str(), "%lf %lf %n", &a, &b, &pos) >= 2 && fabs(a) <= 90 && fabs(b) <= 180) {
        Waypoint w = {a, b, ""};
        if (pos > 0 && l[pos]) strncpy(w.name, l.c_str() + pos, 31); else snprintf(w.name, 32, "%s %d", pfx, (int)v.size() + 1);
        v.push_back(w);
      }
    } f.close();
  };
  rd("/map/waypoints.txt", waypoints, "WPT");
  rd("/map/saved.txt", savedLocs, "Loc");
  // Old builds saved round-trip via points (Loop 1..6 and Start) as normal
  // waypoints. Remove them so pink dots do not come back after a reboot.
  bool hasLoop = false;
  for (const auto &w : waypoints) {
    int n = 0;
    if (sscanf(w.name, "Loop %d", &n) == 1 && n >= 1 && n <= 12) hasLoop = true;
  }
  if (hasLoop) {
    size_t before = waypoints.size();
    waypoints.erase(std::remove_if(waypoints.begin(), waypoints.end(), [](const Waypoint &w) {
      int n = 0;
      if (sscanf(w.name, "Loop %d", &n) == 1 && n >= 1 && n <= 12) return true;
      return strcmp(w.name, "Start") == 0;
    }), waypoints.end());
    if (waypoints.size() != before) saveWpts();
  }
}
static void loadHome() {
  File f = SD.open("/map/home.txt", FILE_READ);
  if (!f) return;
  String l = f.readStringUntil('\n');
  f.close();
  double a, b;
  if (sscanf(l.c_str(), "%lf %lf", &a, &b) == 2 && fabs(a) <= 90 && fabs(b) <= 180) {
    homeValid = true; homeLat = a; homeLon = b;
  }
}

static void saveRecents() {
  if (!sdOk) return;
  File f = SD.open("/map/recent.txt", FILE_WRITE);
  if (f) { for (const auto &w : recents) f.printf("%.7f %.7f %s\n", w.lat, w.lon, w.name); f.close(); }
}
static void loadRecents() {
  if (!sdOk) return;
  recents.clear();
  File f = SD.open("/map/recent.txt", FILE_READ);
  if (!f) return;
  while (f.available() && recents.size() < 8) {
    String l = f.readStringUntil('\n'); l.trim(); double a = 0, b = 0; int pos = 0;
    if (sscanf(l.c_str(), "%lf %lf %n", &a, &b, &pos) >= 2 && fabs(a) <= 90 && fabs(b) <= 180) {
      Waypoint w = {a, b, ""};
      if (pos > 0 && l[pos]) strncpy(w.name, l.c_str() + pos, 31); else snprintf(w.name, 32, "Recent %d", (int)recents.size() + 1);
      recents.push_back(w);
    }
  }
  f.close();
}
static void addRecent(double lat, double lon, const char *name) {
  if (!name || !name[0]) name = "Destination";
  for (auto it = recents.begin(); it != recents.end(); ++it) {
    if (!strcmp(it->name, name) && fabs(it->lat - lat) < 1e-5 && fabs(it->lon - lon) < 1e-5) { recents.erase(it); break; }
  }
  Waypoint w = {lat, lon, ""};
  strncpy(w.name, name, 31); w.name[31] = 0;
  recents.insert(recents.begin(), w);
  if (recents.size() > 8) recents.resize(8);
  saveRecents();
}
static void saveHome() {
  if (!sdOk) return;
  File f = SD.open("/map/home.txt", FILE_WRITE);
  if (!f) return;
  f.printf("%.7f %.7f\n", homeLat, homeLon);
  f.close();
}
static void loadWork() {
  File f = SD.open("/map/work.txt", FILE_READ);
  if (!f) return;
  String l = f.readStringUntil('\n');
  f.close();
  double a, b;
  if (sscanf(l.c_str(), "%lf %lf", &a, &b) == 2 && fabs(a) <= 90 && fabs(b) <= 180) {
    workValid = true; workLat = a; workLon = b;
  }
}
static void saveWork() {
  if (!sdOk) return;
  File f = SD.open("/map/work.txt", FILE_WRITE);
  if (!f) return;
  f.printf("%.7f %.7f\n", workLat, workLon);
  f.close();
}

// Save a point for the Sync app (tiles / places / roads around it).
// Uses the GPS fix when following, else the map crosshair.
static void saveSyncPoint() {
  if (!sdOk) { showToast("No SD card"); return; }
  double la = vLat, lo = vLon;
  if (follow && motion.live()) { la = motion.lat(); lo = motion.lon(); }
  File f = SD.open("/map/sync_point.txt", FILE_WRITE);
  if (!f) { showToast("Cannot save sync point"); return; }
  f.printf("%.6f %.6f Sync point\n", la, lo);
  f.close();
  bool found = false;
  for (auto &s : savedLocs) {
    if (strcmp(s.name, "Sync point") == 0) { s.lat = la; s.lon = lo; found = true; break; }
  }
  if (!found) {
    Waypoint w = {la, lo, ""};
    snprintf(w.name, sizeof(w.name), "Sync point");
    savedLocs.push_back(w);
    savedSel = (int)savedLocs.size() - 1;
  }
  saveWpts();
  char t[48];
  snprintf(t, sizeof(t), "Sync point %.4f, %.4f", la, lo);
  showToast(t);
  dirty = true;
}

static void addTrail() {
  if (!trailOn) return;
  if (!motion.live()) return;
  uint32_t now = millis();
  if (now - lastTrailMs < 2000) return;
  if (trailCnt) {
    const TrailPt &p = trail[(trailHead + TRAIL_N - 1) % TRAIL_N];
    if (geo::distM(p.lat, p.lon, motion.lat(), motion.lon()) < 15) return;
  }
  lastTrailMs = now;
  trail[trailHead] = {(float)motion.lat(), (float)motion.lon()};
  trailHead = (trailHead + 1) % TRAIL_N;
  if (trailCnt < TRAIL_N) trailCnt++;
  dirty = true;
}


static int dowOf(int y, int m, int d) {
  static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (m < 3) y -= 1;
  return (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
}
static bool usDst(int y, int m, int d, int h) {
  if (m < 3 || m > 11) return false;
  if (m > 3 && m < 11) return true;
  if (m == 3) {
    int first = (7 - dowOf(y, 3, 1)) % 7 + 1;
    int second = first + 7;
    return d > second || (d == second && h >= 7);
  }
  int first = (7 - dowOf(y, 11, 1)) % 7 + 1;
  return d < first || (d == first && h < 6);
}


static void fitText(M5Canvas &c, const char *src, int maxW, char *out, int outN) {
  strncpy(out, src, outN - 1);
  out[outN - 1] = 0;
  if (c.textWidth(out) <= maxW) return;
  int len = strlen(out);
  while (len > 0) {
    do { len--; } while (len > 0 && ((uint8_t)out[len] & 0xC0) == 0x80);
    out[len] = 0;
    char tmp[96];
    snprintf(tmp, sizeof(tmp), "%s...", out);
    if (c.textWidth(tmp) <= maxW) { strncpy(out, tmp, outN - 1); out[outN - 1] = 0; return; }
  }
}

static const char *dirName(double lat1, double lon1, double lat2, double lon2) {
  static const char *D[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  double p1 = geo::d2r(lat1), p2 = geo::d2r(lat2), dl = geo::d2r(lon2 - lon1);
  double y = sin(dl) * cos(p2), x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  double b = fmod(geo::r2d(atan2(y, x)) + 360.0 + 22.5, 360.0);
  return D[(int)(b / 45) % 8];
}


static double gcKm(double a, double b, double c, double d) {
  double r = M_PI / 180, s1 = sin((c - a) * r / 2), s2 = sin((d - b) * r / 2);
  double h = s1 * s1 + cos(a * r) * cos(c * r) * s2 * s2;
  return 2 * 6371.0 * asin(sqrt(fmin(1.0, h)));
}

static void fmtDist(float km, char *out) {
  if (km < 0) { out[0] = 0; return; }
  if (ukUnits) {
    float miles = km * 0.621371f;
    if (miles < 0.1f) {
      int yd = (int)lroundf(km * 1000.0f * 1.09361f / 10.0f) * 10;
      if (yd < 10) yd = 10;
      sprintf(out, "%dyd", yd);
    } else if (miles < 10.0f) sprintf(out, "%.1fmi", miles);
    else sprintf(out, "%dmi", (int)lroundf(miles));
    return;
  }
  if (km < 1) sprintf(out, "%dm", (int)(km * 1000));
  else if (km < 100) sprintf(out, "%.1fkm", km);
  else sprintf(out, "%dkm", (int)km);
}


static int localOffsetMin(double lat, double lon, int y, int mo, int d, int h, bool &exact) {
  exact = true;
  if (!geo::outOfChina(lat, lon) && lon > 73 && lon < 135.5) return 8 * 60;
  if (lat > 33 && lat < 39 && lon > 124 && lon < 132) return 9 * 60;
  if (lat > 24 && lat < 46 && lon > 128.5 && lon < 146) return 9 * 60;
  if (lat > 18.5 && lat < 22.5 && lon > -161 && lon < -154) return -10 * 60;
  bool dst = usDst(y, mo, d, h);
  if (lat > 51 && lon < -130) return (dst ? -8 : -9) * 60;
  if (lat > 24 && lat < 60 && lon > -125 && lon < -66) {
    if (lat < 37 && lon > -114.8 && lon < -109) return -7 * 60;
    int base;
    if (lon >= -86.5) base = -5;
    else if (lon >= -101) base = -6;
    else if (lon >= -114.5) base = -7;
    else base = -8;
    return (base + (dst ? 1 : 0)) * 60;
  }
  exact = false;
  return (int)lround(lon / 15.0) * 60;
}


static bool localTimeStr(char *out, bool withMark) {
  int y, mo, d, h, mi, sc;
  if (!gnss.utcNow(y, mo, d, h, mi, sc)) return false;
  double la, lo;
  if (!havePos(la, lo)) { la = vLat; lo = vLon; }
  bool exact;
  int off = localOffsetMin(la, lo, y, mo, d, h, exact);
  int t = ((h * 60 + mi + off) % 1440 + 1440) % 1440;
  sprintf(out, "%s%02d:%02d", (withMark && !exact) ? "~" : "", t / 60, t % 60);
  return true;
}

// Local clock time plus addMin minutes (for arrival time). False if no GPS time.
static bool localClockPlus(int addMin, char *out, int outN) {
  int y, mo, d, h, mi, sc;
  if (!gnss.utcNow(y, mo, d, h, mi, sc)) return false;
  double la, lo;
  if (!havePos(la, lo)) { la = vLat; lo = vLon; }
  bool exact;
  int off = localOffsetMin(la, lo, y, mo, d, h, exact);
  int t = ((h * 60 + mi + off + addMin) % 1440 + 1440) % 1440;
  snprintf(out, outN, "%02d:%02d", t / 60, t % 60);
  return true;
}

// Fixed ETA speed per travel mode. GPS speed readings are noisy at walking
// and cycling pace, so the ETA uses distance and the mode speed only.
// (Local road speed limits are not stored in the current road packs.)
static float etaSpeedKmh() {
  return ukUnits ? ETA_MPH[etaMode] * 1.60934f : ETA_KMH_METRIC[etaMode];
}
static int etaMinutes(double meters) {
  if (meters < 0) meters = 0;
  return (int)ceil(meters / 1000.0 / etaSpeedKmh() * 60.0);
}

// Typical UK driving speeds per road class. The road packs store the class
// but no speed limit, so these are class estimates, not local limits.
static float carClassSpeedKmh(int cls) {
  float mph;
  switch (cls) {
    case 1: mph = 70.0f; break;   // motorway / trunk
    case 2: mph = 50.0f; break;   // main road (A/B road)
    case 3: mph = 20.0f; break;   // local street
    default: mph = 35.0f; break;  // unknown class / direct line
  }
  return mph * 1.60934f;
}

// ETA for the route left after the matched segment. Walk and cycle use the
// fixed mode speed; drive uses distance and road-class speed for each piece.
static int routeEtaMinutes(int fromSeg, double pLat, double pLon) {
  int n = (int)activeRoute.size();
  if (fromSeg >= n - 1) return 1;
  if (etaMode != 2) {
    double rem = geo::distM(pLat, pLon, activeRoute[fromSeg + 1].lat, activeRoute[fromSeg + 1].lon);
    for (int i = fromSeg + 1; i + 1 < n; i++)
      rem += geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
    return etaMinutes(rem);
  }
  double hours = 0;
  for (int i = fromSeg; i + 1 < n; i++) {
    double seg = geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
    if (i == fromSeg) {
      double done = geo::distM(activeRoute[i].lat, activeRoute[i].lon, pLat, pLon);
      seg -= done;
      if (seg < 0) seg = 0;
    }
    if (seg <= 0) continue;
    float sp = carClassSpeedKmh(activeRoute[i + 1].cls);
    if (sp < 5.0f) sp = 5.0f;
    hours += (seg / 1000.0) / sp;
  }
  int m = (int)ceil(hours * 60.0);
  if (m < 1) m = 1;
  return m;
}
static void fmtEta(int mins, char *out, int outN) {
  if (mins < 60) snprintf(out, outN, "%dm", mins);
  else if (mins < 600) snprintf(out, outN, "%dh%02dm", mins / 60, mins % 60);
  else snprintf(out, outN, "%dh", mins / 60);
}


struct LocalNode { float lat, lon; uint32_t origIdx, edgeOff; uint16_t edgeCnt, mask; };
struct SnapCand { int a, b; float lat, lon, dist; uint8_t cls; };
struct RevEdge { uint16_t from, cost; };  // reverse search neighbor (forward edge from -> current, pre-costed)

// Sort nodes by file index with an explicit stack (no recursion). Keeps the
// loop task stack small even with 3000 nodes. Equal keys keep any order.
static void sortLocalNodes(LocalNode *a, int n) {
  if (n < 2) return;
  int stk[48];
  int nStk = 0;
  stk[nStk++] = 0;
  stk[nStk++] = n - 1;
  while (nStk > 0) {
    int hi = stk[--nStk], lo = stk[--nStk];
    while (lo < hi) {
      uint32_t pivot = a[lo + ((hi - lo) >> 1)].origIdx;
      int i = lo, j = hi;
      while (i <= j) {
        while (a[i].origIdx < pivot) i++;
        while (a[j].origIdx > pivot) j--;
        if (i <= j) { LocalNode t = a[i]; a[i] = a[j]; a[j] = t; i++; j--; }
      }
      // Recurse into the smaller half by stack, loop on the larger half.
      if (j - lo < hi - i) {
        if (i < hi) { if (nStk + 2 > 48) return; stk[nStk++] = i; stk[nStk++] = hi; }
        hi = j;
      } else {
        if (lo < j) { if (nStk + 2 > 48) return; stk[nStk++] = lo; stk[nStk++] = j; }
        lo = i;
      }
    }
  }
}

// Road type and one-way helpers.
// Edge pad bits: bits 0..2 = class, bit 8 (0x100) = no entry in this direction,
// bit 9 (0x200) = closed to cars (gate, bollard, private road, closure).
// Class: 0 unknown/old file, 1 motorway/trunk, 2 main road,
//        3 local street, 4 pedestrian street, 5 path.
// Node mask bits: bit0 car, bit1 bike, bit2 walk (0 = old file, all modes).
static inline int roadClass(uint16_t flags) { return flags & 7; }
static inline uint16_t modeNodeBit() { return etaMode == 2 ? 1 : (etaMode == 1 ? 2 : 4); }
static inline bool edgeAllowed(uint16_t flags, int mode) {
  int cls = roadClass(flags);
  if (cls == 0) return true;                       // old road file: allow all
  if (mode == 2) {                                  // drive
    if (flags & 0x100) return false;                // one-way, wrong way
    if (flags & 0x200) return false;                // closed to cars
    if (cls == 4 || cls == 5) return false;         // pedestrian street / path
    return true;
  }
  if (cls == 1) return false;                       // motorway/trunk: not for walk or bike
  return true;                                      // walk and cycle
}
static inline float edgeCostM(uint16_t flags, uint16_t distM, int mode) {
  float c = (float)distM;
  int cls = roadClass(flags);
  if (cls == 0) return c;
  if (mode == 2) {                                  // drive: small push off local streets
    if (cls == 3) return c * 1.15f;
    return c;
  }
  // Walk and cycle both prefer streets and pavements over park paths and
  // pedestrian walkways. Same penalty, so both modes pick the same route.
  if (mode == 1 || mode == 0) {
    if (cls == 5) return c * 1.10f;
    if (cls == 4) return c * 1.30f;
    return c;
  }
  return c;
}

static void closestPtOnSeg(double pLat, double pLon, double aLat, double aLon, double bLat, double bLon, double &outLat, double &outLon, double &outDistM) {
  double cosL = cos(pLat * 3.141592653589793 / 180.0);
  double ax = (aLon - pLon) * cosL, ay = aLat - pLat;
  double bx = (bLon - pLon) * cosL, by = bLat - pLat;
  double dx = bx - ax, dy = by - ay;
  double len2 = dx * dx + dy * dy;
  double t = (len2 > 1e-18) ? (-(ax * dx + ay * dy) / len2) : 0.0;
  if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
  outLat = aLat + t * (bLat - aLat);
  outLon = aLon + t * (bLon - aLon);
  outDistM = geo::distM(pLat, pLon, outLat, outLon);
}

// Remove tiny zigzags and duplicate points from a route line. Real corners
// stay; small jitter around footway crossings becomes one clean segment.
static void cleanRoutePts(std::vector<RoutePt> &p) {
  if (p.size() < 3) return;
  const double M = 111320.0;
  // Compact in place: no temporary vector, so a reroute does not allocate
  // and free another full route buffer on a busy heap.
  size_t w = 0;
  for (size_t r = 0; r < p.size(); r++) {
    RoutePt pt = p[r];
    while (w >= 2) {
      const RoutePt &a = p[w - 2], &b = p[w - 1];
      double abl = geo::distM(a.lat, a.lon, b.lat, b.lon);
      double bcl = geo::distM(b.lat, b.lon, pt.lat, pt.lon);
      double acl = geo::distM(a.lat, a.lon, pt.lat, pt.lon);
      if (abl < 0.5 || bcl < 0.5) { w--; continue; }
      // Keep the point before a road-type change, so the path prompt can see
      // where the route leaves a street or a footpath.
      if (b.cls && pt.cls && b.cls != pt.cls) break;
      double cosL = cos(geo::d2r((a.lat + pt.lat) * 0.5));
      double bx = (b.lon - a.lon) * cosL * M, by = ((double)b.lat - a.lat) * M;
      double cx = (pt.lon - a.lon) * cosL * M, cy = ((double)pt.lat - a.lat) * M;
      double ac = sqrt(cx * cx + cy * cy);
      double cross = ac > 0.001 ? fabs(bx * cy - by * cx) / ac : 0.0;
      if (cross < 2.0 && fabs(abl + bcl - acl) < 4.0) { w--; continue; }
      break;
    }
    p[w++] = pt;
  }
  p.resize(w);
}

struct EdgeCacheEnt { uint32_t orig; RoadEdge e[16]; };
static const int EDGE_CACHE_N = 32;

static bool aStarSegBox(File &f, uint32_t nCnt, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &out, double &outM, double snapMargin,
                        bool indexed, uint32_t nodeBase, uint32_t eBase, uint16_t gridN,
                        double gMinLat, double gMaxLat, double gMinLon, double gMaxLon, double boxPad, bool forwardOnlyTier) {
  if (!f || nCnt == 0 || nCnt > 40000000 || (!indexed && nCnt > 500000)) { routeFailReason = "Bad road header"; return false; }
  out.clear();
  // Small direct-mapped cache of node edge lists. The same node edges are
  // read in snapping, reverse-build, and both search sides. 32 x 16 edges
  // costs about 4.4 KB of static RAM and saves many SD reads per route.
  static EdgeCacheEnt g_ecache[EDGE_CACHE_N];
  for (int i = 0; i < EDGE_CACHE_N; i++) g_ecache[i].orig = 0xFFFFFFFFu;
  // Keep the route work out of the stack. These buffers live in .bss.
  static uint32_t g_rowBuf[513];
  static uint16_t g_pathBuf[2048];  // 30 km coarse piece can pass many nodes
  static RoadEdge g_eb[16];
  static SnapCand g_gc[32];
  // Road class of the edge into each search node (forward half, then backward
  // half for drive). Used for per-road-class car ETA speed. 2 x 3000 bytes.
  static uint8_t g_cls[6002];
  // No PSRAM: bidirectional search needs two frontiers. Walk/Cycle use both
  // directions of every allowed edge (one-way is ignored), so they need NO
  // reverse table. Drive needs a reverse table for one-way roads.
  // Heuristics are computed on the fly, so there are no per-node h arrays.
  // locG is reused as the node-selection score while loading nodes.
  int maxLoc = 3000;
  // Leave heap headroom for route vectors and audio. If RAM is low, start
  // with a smaller search so malloc never fails at a bad moment.
  // The node arrays are 36 B per node at worst (down from 38 B), and they are
  // sized to the real node count after loading, so sparse boxes use less.
  uint32_t freeH = ESP.getFreeHeap();
  while (maxLoc > 300 && (uint32_t)maxLoc * 36u + 48000u > freeH) maxLoc = (maxLoc * 3) / 5;
  LocalNode *locNodes = nullptr;
  int16_t *locParent = nullptr, *locParentB = nullptr;
  int16_t *locHeap = nullptr, *locHeapB = nullptr, *locHeapPos = nullptr, *locHeapPosB = nullptr;
  uint16_t *locG = nullptr, *locGB = nullptr;
  uint32_t *revOff = nullptr;
  RevEdge *revE = nullptr;
  // Step 1: load nodes. Only the node array and the selection heap are needed
  // (26 B per slot), so the load fits even when the heap is small.
  for (;;) {
    locNodes = (LocalNode *)malloc(sizeof(LocalNode) * maxLoc);
    locG = (uint16_t *)malloc(sizeof(uint16_t) * maxLoc);
    locHeap = (int16_t *)malloc(sizeof(int16_t) * (maxLoc + 1));
    locHeapPos = (int16_t *)malloc(sizeof(int16_t) * maxLoc);
    if (locNodes && locG && locHeap && locHeapPos) break;
    free(locNodes); locNodes = nullptr;
    free(locG); locG = nullptr;
    free(locHeap); locHeap = nullptr;
    free(locHeapPos); locHeapPos = nullptr;
    if (maxLoc <= 300) { routeFailReason = "Low RAM"; return false; }
    maxLoc = (maxLoc * 3) / 5;
    if (maxLoc < 300) maxLoc = 300;
  }

  // Read nodes near the route box. For RD03 files the nodes are sorted into a
  // grid and there is a cell index at the front, so only the cells covering
  // the route are read from SD. Old RD01/RD02 files read every node.
  const uint32_t NSZ = 16, ESZ = 8;
  double midLat = (lat1 + lat2) * 0.5, midLon = (lon1 + lon2) * 0.5;
  // boxPad comes from aStarSeg: a tighter box for short legs, the old wide
  // box for coarse long-road links (snapMargin 6 km).
  double halfD = geo::distM(lat1, lon1, lat2, lon2) * 0.5 + boxPad;
  double cosMid = cos(geo::d2r(midLat));
  double sdx = (lon2 - lon1) * cosMid, sdy = lat2 - lat1;
  double segLen2 = sdx * sdx + sdy * sdy;
  const double M_PER_DEG = 111320.0;

  int locCnt = 0, heapN = 0;
  uint32_t lastPoll = millis();
  static RoadNode buf[256];
  // Max-heap by corridor score (worst at root), using locHeap/locHeapPos
  // before A* uses them. Replaces the old O(n) worst scan on every candidate.
  auto selSwap = [&](int a, int b) {
    int16_t ia = locHeap[a], ib = locHeap[b];
    locHeap[a] = ib; locHeap[b] = ia;
    locHeapPos[ib] = (int16_t)a; locHeapPos[ia] = (int16_t)b;
  };
  auto selUp = [&](int i) {
    while (i > 0) {
      int p = (i - 1) >> 1;
      if (locG[locHeap[p]] >= locG[locHeap[i]]) break;
      selSwap(p, i); i = p;
    }
  };
  auto selDown = [&](int i) {
    for (;;) {
      int l = i * 2 + 1, r = l + 1, m = i;
      if (l < heapN && locG[locHeap[l]] > locG[locHeap[m]]) m = l;
      if (r < heapN && locG[locHeap[r]] > locG[locHeap[m]]) m = r;
      if (m == i) break;
      selSwap(i, m); i = m;
    }
  };
  auto takeNode = [&](const RoadNode &nd, uint32_t origIdx) {
    double dm = geo::distM(midLat, midLon, nd.lat, nd.lon);
    if (dm > halfD) return;
    // Keep nodes near the start-goal line; when full, drop the farthest.
    double vx = (nd.lon - lon1) * cosMid, vy = nd.lat - lat1;
    double t = segLen2 > 1e-18 ? (vx * sdx + vy * sdy) / segLen2 : 0.0;
    if (t < 0) t = 0; else if (t > 1) t = 1;
    double ex = vx - t * sdx, ey = vy - t * sdy;
    float score = (float)(sqrt(ex * ex + ey * ey) * M_PER_DEG);
    if (nd.pad != 0 && !(nd.pad & modeNodeBit())) return;
    uint16_t sc = score >= 65534.0f ? 65534 : (uint16_t)lroundf(score);
    if (locCnt < maxLoc) {
      int pos = locCnt;
      locNodes[pos] = {nd.lat, nd.lon, origIdx, nd.edgeOff, nd.edgeCnt, nd.pad};
      locG[pos] = sc;
      int k = heapN++;
      locHeap[k] = (int16_t)pos;
      locHeapPos[pos] = (int16_t)k;
      selUp(k);
      locCnt++;
    } else if (heapN > 0 && sc < locG[locHeap[0]]) {
      int wi = locHeap[0];
      locNodes[wi] = {nd.lat, nd.lon, origIdx, nd.edgeOff, nd.edgeCnt, nd.pad};
      locG[wi] = sc;
      selDown(0);
    }
  };
  if (indexed) {
    double dLat = halfD / 111320.0;
    double dLon = halfD / (111320.0 * fmax(0.05, cosMid));
    double la0 = fmax(gMinLat, fmin(lat1, lat2) - dLat), la1 = fmin(gMaxLat, fmax(lat1, lat2) + dLat);
    double lo0 = fmax(gMinLon, fmin(lon1, lon2) - dLon), lo1 = fmin(gMaxLon, fmax(lon1, lon2) + dLon);
    double laSpan = gMaxLat - gMinLat, loSpan = gMaxLon - gMinLon;
    if (la0 <= la1 && lo0 <= lo1 && laSpan > 0 && loSpan > 0) {
      int gx0 = (int)floor((lo0 - gMinLon) / loSpan * gridN);
      int gx1 = (int)floor((lo1 - gMinLon) / loSpan * gridN);
      int gy0 = (int)floor((la0 - gMinLat) / laSpan * gridN);
      int gy1 = (int)floor((la1 - gMinLat) / laSpan * gridN);
      if (gx0 < 0) gx0 = 0;
      if (gy0 < 0) gy0 = 0;
      if (gx1 >= gridN) gx1 = gridN - 1;
      if (gy1 >= gridN) gy1 = gridN - 1;
      uint32_t *rowBuf = g_rowBuf;
      for (int gy = gy0; gy <= gy1; gy++) {
        int need = gx1 - gx0 + 2;
        if (need > 513) need = 513;
        uint32_t roff = 32 + (uint32_t)(gy * gridN + gx0) * 4;
        if (!f.seek(roff) || f.read((uint8_t *)rowBuf, need * 4) != need * 4) continue;
        // All cells in the row span are one contiguous node range. Read it
        // in 256-node blocks instead of one seek per grid cell.
        uint32_t idx = rowBuf[0], end = rowBuf[gx1 - gx0 + 1];
        if (end > nCnt) end = nCnt;
        if (idx >= end || idx >= nCnt) continue;
        while (idx < end) {
          uint32_t n = min((uint32_t)256, end - idx);
          if (!f.seek(nodeBase + idx * NSZ) || f.read((uint8_t *)buf, n * NSZ) != (int)(n * NSZ)) break;
          for (uint32_t k = 0; k < n; k++) takeNode(buf[k], idx + k);
          idx += n;
          uint32_t nowM = millis();
          if (nowM - lastPoll > 40) { gnss.poll(); delay(1); lastPoll = nowM; }
        }
        uint32_t nowM = millis();
        if (nowM - lastPoll > 50) { gnss.poll(); delay(1); lastPoll = nowM; }
      }
    }
  } else {
    for (uint32_t i = 0; i < nCnt; i += 256) {
      uint32_t n = min((uint32_t)256, nCnt - i);
      if (!f.seek(nodeBase + i * NSZ) || f.read((uint8_t *)buf, n * NSZ) != (int)(n * NSZ)) break;
      for (uint32_t k = 0; k < n; k++) takeNode(buf[k], i + k);
      uint32_t nowM = millis();
      if (nowM - lastPoll > 40) { gnss.poll(); delay(1); lastPoll = nowM; }
    }
  }

  if (locCnt > 1) sortLocalNodes(locNodes, locCnt);
  // Step 2: shrink the load buffers to the real node count and allocate the
  // search arrays for that count. A sparse box then uses only its own nodes,
  // not a full maxLoc block.
  int nLoc = locCnt;
  if (nLoc < 2) {
    routeFailReason = "0 roads in box";
    free(locNodes); free(locG); free(locHeap); free(locHeapPos);
    return false;
  }
  {
    LocalNode *rn = (LocalNode *)realloc(locNodes, sizeof(LocalNode) * nLoc);
    if (rn) locNodes = rn;
    uint16_t *rg = (uint16_t *)realloc(locG, sizeof(uint16_t) * nLoc);
    if (rg) locG = rg;
    int16_t *rh = (int16_t *)realloc(locHeap, sizeof(int16_t) * (nLoc + 1));
    if (rh) locHeap = rh;
    int16_t *rp = (int16_t *)realloc(locHeapPos, sizeof(int16_t) * nLoc);
    if (rp) locHeapPos = rp;
  }
  locParent = (int16_t *)malloc(sizeof(int16_t) * nLoc);
  locParentB = (int16_t *)malloc(sizeof(int16_t) * nLoc);
  locGB = (uint16_t *)malloc(sizeof(uint16_t) * nLoc);
  locHeapB = (int16_t *)malloc(sizeof(int16_t) * (nLoc + 1));
  locHeapPosB = (int16_t *)malloc(sizeof(int16_t) * nLoc);
  if (etaMode == 2) revOff = (uint32_t *)malloc(sizeof(uint32_t) * (nLoc + 1));
  if (!locParent || !locParentB || !locGB || !locHeapB || !locHeapPosB || (etaMode == 2 && !revOff)) {
    routeFailReason = "Low RAM";
    free(locNodes); free(locG); free(locHeap); free(locHeapPos);
    free(locParent); free(locParentB); free(locGB); free(locHeapB); free(locHeapPosB); free(revOff);
    return false;
  }

  auto findLocal = [&](uint32_t orig) -> int {
    int lo = 0, hi = locCnt - 1;
    while (lo <= hi) {
      int mid = (lo + hi) >> 1;
      if (locNodes[mid].origIdx == orig) return mid;
      if (locNodes[mid].origIdx < orig) lo = mid + 1; else hi = mid - 1;
    }
    return -1;
  };
  // Read one chunk of a node's edges. Nodes with 16 edges or fewer stay in
  // the cache, so later passes reuse them without another SD card read.
  auto loadChunk = [&](int u, uint16_t done, RoadEdge *dst) -> uint16_t {
    uint16_t edgeCnt = locNodes[u].edgeCnt;
    if (done >= edgeCnt) return 0;
    uint16_t want = min((uint16_t)16, (uint16_t)(edgeCnt - done));
    if (done == 0 && edgeCnt <= 16) {
      uint32_t orig = locNodes[u].origIdx;
      int slot = (int)((orig * 2654435761u) >> 27) & (EDGE_CACHE_N - 1);
      EdgeCacheEnt &ce = g_ecache[slot];
      if (ce.orig == orig) { memcpy(dst, ce.e, want * sizeof(RoadEdge)); return want; }
      if (!f.seek(eBase + locNodes[u].edgeOff * ESZ) || f.read((uint8_t *)ce.e, want * ESZ) != (int)(want * ESZ)) { ce.orig = 0xFFFFFFFFu; return 0; }
      ce.orig = orig;
      memcpy(dst, ce.e, want * sizeof(RoadEdge));
      return want;
    }
    if (!f.seek(eBase + (locNodes[u].edgeOff + done) * ESZ) || f.read((uint8_t *)dst, want * ESZ) != (int)(want * ESZ)) return 0;
    return want;
  };

  bool ok = false;
  {
    // Snap Start and Goal perpendicularly onto the closest road SEGMENT (not just intersections!)
    int sA = -1, sB = -1, gA = -1, gB = -1;
    double sLat = lat1, sLon = lon1, best1 = 1e18;
    double gLat = lat2, gLon = lon2, best2 = 1e18;
    uint8_t gBestCls = 0;
    RoadEdge *eb = g_eb;
    // Walk: keep all allowed goal segments close to the nearest one. A
    // building coordinate can sit closer to a back path than to the front
    // pavement, so the walk search picks the segment with the lowest total
    // route cost within this small snap margin, not just the closest one.
    SnapCand *gc = g_gc;
    int gcN = 0;
    bool multiGoal = (etaMode == 0);

    // First find the nearest road NODE to start and goal (no SD edge reads).
    for (int i = 0; i < locCnt; i++) {
      double d1 = geo::distM(lat1, lon1, locNodes[i].lat, locNodes[i].lon);
      if (d1 < best1) { best1 = d1; sA = i; sB = i; sLat = locNodes[i].lat; sLon = locNodes[i].lon; }
      double d2 = geo::distM(lat2, lon2, locNodes[i].lat, locNodes[i].lon);
      if (d2 < best2) { best2 = d2; gA = i; gB = i; gLat = locNodes[i].lat; gLon = locNodes[i].lon; }
    }
    // Only check segments near the nearest node. A road edge is shorter than
    // snapMargin (450 m streets, 1200 m main roads, 6000 m coarse long-road
    // tier), so an edge that passes closer than the nearest node must touch a
    // node in this range.
    double snapMax = snapMargin > 1200.0 ? snapMargin : 2500.0;
    double snapRadS = best1 + snapMargin, snapRadG = best2 + snapMargin;
    if (snapRadS > snapMax) snapRadS = snapMax;
    if (snapRadG > snapMax) snapRadG = snapMax;
    for (int i = 0; i < locCnt; i++) {
      double d1 = geo::distM(lat1, lon1, locNodes[i].lat, locNodes[i].lon);
      double d2 = geo::distM(lat2, lon2, locNodes[i].lat, locNodes[i].lon);
      bool chkS = d1 <= snapRadS, chkG = d2 <= snapRadG;
      if (!chkS && !chkG) continue;
      for (uint16_t done = 0; done < locNodes[i].edgeCnt;) {
        uint16_t ec = loadChunk(i, done, eb);
        if (!ec) break;
        done += ec;
        for (uint16_t k = 0; k < ec; k++) {
          int j = findLocal(eb[k].to);
          if (j <= i) continue;
          if (!edgeAllowed(eb[k].pad, etaMode)) continue;
          double plat, plon, pd;
          if (chkS) {
            closestPtOnSeg(lat1, lon1, locNodes[i].lat, locNodes[i].lon, locNodes[j].lat, locNodes[j].lon, plat, plon, pd);
            if (pd < best1) { best1 = pd; sA = i; sB = j; sLat = plat; sLon = plon; }
          }
          if (chkG) {
            closestPtOnSeg(lat2, lon2, locNodes[i].lat, locNodes[i].lon, locNodes[j].lat, locNodes[j].lon, plat, plon, pd);
            if (pd < best2) { best2 = pd; gA = i; gB = j; gLat = plat; gLon = plon; gBestCls = (uint8_t)roadClass(eb[k].pad); }
            if (multiGoal && pd <= best2 + 20.0) {
              SnapCand nc = {i, j, (float)plat, (float)plon, (float)pd, (uint8_t)roadClass(eb[k].pad)};
              if (gcN < 32) gc[gcN++] = nc;
              else {
                int wi = 0;
                for (int w = 1; w < gcN; w++) if (gc[w].dist > gc[wi].dist) wi = w;
                if (pd < gc[wi].dist) gc[wi] = nc;
              }
            }
          }
        }
      }
      if ((i & 63) == 0) gnss.poll();
      if ((i & 511) == 0) delay(1);
    }

    if (multiGoal) {
      int w = 0;
      for (int c = 0; c < gcN; c++) if (gc[c].dist <= best2 + 20.5) gc[w++] = gc[c];
      gcN = w;
      if (gcN == 0 && gA >= 0) { gc[0] = {gA, gB, (float)gLat, (float)gLon, (float)best2, gBestCls}; gcN = 1; }
    }

    if (sA < 0 || best1 > snapMax) routeFailReason = "Start >2.5km road";
    else if (gA < 0) routeFailReason = "End not in box";
    else if ((sA == gA && sB == gB) || (sA == gB && sB == gA)) {
      // Both points snapped onto the exact same street segment!
      out.push_back({(float)sLat, (float)sLon, 0});
      out.push_back({(float)gLat, (float)gLon, 0});
      outM = best1 + best2 + geo::distM(sLat, sLon, gLat, gLon);
      ok = true;
    } else {
      // Drive only: build reverse adjacency for backward search. Only allowed
      // forward edges are added, so Drive cannot go the wrong way on a
      // one-way road in reverse. Walk/Cycle ignore one-way bits and their
      // forward graph already has both directions, so they need no table.
      // Drive short leg: try a forward-only search first. It needs no reverse
      // table and no backward frontier, so it saves RAM and SD reads. If it
      // fails, the full bidirectional search below still runs.
      // Junction level for voice prompts: 1 = any graph node with more than
      // 2 edges (used to find turns), 2 = a real road junction (3 or more
      // allowed road-class edges). A footpath crossing or a bend stays at 1.
      auto nodeXing = [&](int li) -> uint8_t {
        if (locNodes[li].edgeCnt <= 2) return 0;
        int road = 0;
        bool hasMain = false;
        uint16_t ecnt = locNodes[li].edgeCnt, done = 0;
        RoadEdge xeb[16];
        while (done < ecnt && !(road >= 3 && (hasMain || etaMode != 0))) {
          uint16_t ec = loadChunk(li, done, xeb);
          if (!ec) break;
          done += ec;
          for (uint16_t k = 0; k < ec; k++) {
            if (!edgeAllowed(xeb[k].pad, etaMode)) continue;
            int cls = roadClass(xeb[k].pad);
            if (cls == 2) hasMain = true;
            if (cls >= 1 && cls <= 3) road++;
          }
        }
        uint8_t v = road >= 3 ? 2 : 1;
        // Walk: a 4-way node with a main road (class 2) is a road crossing.
        // It is only used when the route itself is not on that main road.
        if (etaMode == 0 && hasMain && ecnt >= 4) v |= 4;
        return v;
      };
      double fwdDist = geo::distM(lat1, lon1, lat2, lon2);
      bool shortFwd = etaMode == 2 && fwdDist <= 3000.0;
      bool longFwd = etaMode == 2 && forwardOnlyTier;
      if (etaMode == 2 && !ok && (shortFwd || longFwd) && gA >= 0) {
        for (int i = 0; i < locCnt; i++) { locG[i] = 65535; locParent[i] = -1; locHeapPos[i] = -1; }
        int hN = 0;
        const double DEG_M = 111195.0;
        auto fDist = [&](int node, double tLat, double tLon) -> float {
          double dx = (locNodes[node].lon - tLon) * cosMid * DEG_M;
          double dy = (locNodes[node].lat - tLat) * DEG_M;
          return (float)sqrt(dx * dx + dy * dy);
        };
        float fHw = longFwd ? 1.20f : 1.0f;  // coarse long roads: a little greedy
        auto fKey = [&](int node) -> float { return (float)locG[node] + fHw * fDist(node, gLat, gLon); };
        auto fTurn = [&](int prev, int u, int next) -> float {
          if (prev < 0 || next < 0) return 0.0f;
          double ax = (locNodes[u].lon - locNodes[prev].lon) * cosMid, ay = locNodes[u].lat - locNodes[prev].lat;
          double bx = (locNodes[next].lon - locNodes[u].lon) * cosMid, by = locNodes[next].lat - locNodes[u].lat;
          double al = sqrt(ax * ax + ay * ay), bl = sqrt(bx * bx + by * by);
          if (al <= 1e-9 || bl <= 1e-9) return 0.0f;
          double cs = (ax * bx + ay * by) / (al * bl);
          if (cs >= 0.866) return 0.0f;
          return 30.0f * (float)((1.0 - cs) * 0.5);
        };
        auto fSwap = [&](int a, int b) {
          int16_t t = locHeap[a]; locHeap[a] = locHeap[b]; locHeap[b] = t;
          locHeapPos[locHeap[a]] = (int16_t)a; locHeapPos[locHeap[b]] = (int16_t)b;
        };
        auto fUp = [&](int i) {
          while (i > 0) {
            int p = (i - 1) >> 1;
            if (fKey(locHeap[i]) < fKey(locHeap[p])) { fSwap(i, p); i = p; } else break;
          }
        };
        auto fDown = [&](int i) {
          for (;;) {
            int l = i * 2 + 1, r = l + 1, m = i;
            if (l < hN && fKey(locHeap[l]) < fKey(locHeap[m])) m = l;
            if (r < hN && fKey(locHeap[r]) < fKey(locHeap[m])) m = r;
            if (m == i) break;
            fSwap(i, m); i = m;
          }
        };
        auto fSeed = [&](int node, float gv) {
          if (node < 0 || gv >= 65534.0f || gv >= (float)locG[node]) return;
          locG[node] = (uint16_t)lroundf(gv);
          if (locHeapPos[node] < 0) {
            int k = hN++; locHeap[k] = (int16_t)node; locHeapPos[node] = (int16_t)k; fUp(k);
          } else fUp(locHeapPos[node]);
        };
        fSeed(sA, (float)geo::distM(lat1, lon1, locNodes[sA].lat, locNodes[sA].lon));
        if (sB != sA) fSeed(sB, (float)geo::distM(lat1, lon1, locNodes[sB].lat, locNodes[sB].lon));
        int reached = -1, fIter = 0;
        while (hN > 0) {
          int u = locHeap[0];
          hN--;
          if (hN > 0) { locHeap[0] = locHeap[hN]; locHeapPos[locHeap[0]] = 0; fDown(0); }
          locHeapPos[u] = -2;
          if (u == gA || u == gB) { reached = u; break; }
          uint16_t edgeCnt = locNodes[u].edgeCnt;
          for (uint16_t done = 0; done < edgeCnt;) {
            uint16_t ec = loadChunk(u, done, eb);
            if (!ec) break;
            done += ec;
            for (uint16_t k = 0; k < ec; k++) {
              int v = findLocal(eb[k].to);
              if (v < 0 || locHeapPos[v] == -2) continue;
              if (!edgeAllowed(eb[k].pad, etaMode)) continue;
              float ng = (float)locG[u] + edgeCostM(eb[k].pad, eb[k].distM, etaMode) + fTurn(locParent[u], u, v);
              if (ng < (float)locG[v] && ng < 65534.0f) {
                locG[v] = (uint16_t)lroundf(ng); locParent[v] = (int16_t)u;
                g_cls[v] = (uint8_t)roadClass(eb[k].pad);
                if (locHeapPos[v] < 0) {
                  int kk = hN++; locHeap[kk] = (int16_t)v; locHeapPos[v] = (int16_t)kk; fUp(kk);
                } else fUp(locHeapPos[v]);
              }
            }
          }
          if ((++fIter & 31) == 0) { gnss.poll(); if ((fIter & 1023) == 0) delay(1); }
        }
        if (reached >= 0) {
          out.push_back({(float)sLat, (float)sLon, 0, 0});
          int pCnt = 0, cur = reached;
          while (cur >= 0 && pCnt < 2048) { g_pathBuf[pCnt++] = (uint16_t)cur; cur = locParent[cur]; }
          for (int i = pCnt - 1; i >= 0; i--) {
            uint8_t c = g_cls[g_pathBuf[i]];
            out.push_back({locNodes[g_pathBuf[i]].lat, locNodes[g_pathBuf[i]].lon, nodeXing(g_pathBuf[i]), c});
          }
          uint8_t lastCls = pCnt > 0 ? g_cls[g_pathBuf[0]] : 0;
          out.push_back({(float)gLat, (float)gLon, 0, lastCls});
          cleanRoutePts(out);
          outM = 0;
          for (size_t oi = 1; oi < out.size(); oi++) outM += geo::distM(out[oi - 1].lat, out[oi - 1].lon, out[oi].lat, out[oi].lon);
          ok = true;
        }
      }
      if (etaMode == 2 && !ok && !forwardOnlyTier) {
        for (int i = 0; i <= locCnt; i++) revOff[i] = 0;
        for (int u = 0; u < locCnt; u++) {
          uint16_t edgeCnt = locNodes[u].edgeCnt;
          for (uint16_t done = 0; done < edgeCnt;) {
            uint16_t ec = loadChunk(u, done, eb);
            if (!ec) break;
            done += ec;
            for (uint16_t k = 0; k < ec; k++) {
              if (!edgeAllowed(eb[k].pad, etaMode)) continue;
              int v = findLocal(eb[k].to);
              if (v >= 0) revOff[v + 1]++;
            }
          }
          if ((u & 63) == 0) gnss.poll();
          if ((u & 511) == 0) delay(1);
        }
        for (int i = 1; i <= locCnt; i++) revOff[i] += revOff[i - 1];
        uint32_t totalRev = revOff[locCnt];
        if (totalRev > 0) {
          revE = (RevEdge *)malloc(sizeof(RevEdge) * totalRev);
          if (!revE) {
            free(locNodes); free(locParent); free(locParentB); free(locG); free(locGB);
            free(locHeap); free(locHeapB); free(locHeapPos); free(locHeapPosB); free(revOff);
            routeFailReason = "Low RAM";
            return false;
          }
          uint32_t *cursor = (uint32_t *)malloc(sizeof(uint32_t) * locCnt);
          if (!cursor) {
            free(revE); revE = nullptr;
            free(locNodes); free(locParent); free(locParentB); free(locG); free(locGB);
            free(locHeap); free(locHeapB); free(locHeapPos); free(locHeapPosB); free(revOff);
            routeFailReason = "Low RAM";
            return false;
          }
          for (int i = 0; i < locCnt; i++) cursor[i] = revOff[i];
          for (int u = 0; u < locCnt; u++) {
            uint16_t edgeCnt = locNodes[u].edgeCnt;
            for (uint16_t done = 0; done < edgeCnt;) {
              uint16_t ec = loadChunk(u, done, eb);
              if (!ec) break;
              done += ec;
              for (uint16_t k = 0; k < ec; k++) {
                if (!edgeAllowed(eb[k].pad, etaMode)) continue;
                int v = findLocal(eb[k].to);
                if (v < 0) continue;
                uint32_t pos = cursor[v]++;
                float c = edgeCostM(eb[k].pad, eb[k].distM, etaMode);
                if (c < 1.0f) c = 1.0f;
                if (c > 65534.0f) c = 65534.0f;
                // u is a local node index (< 3000), so the top 3 bits are free for the road class.
                revE[pos].from = (uint16_t)(u | ((uint16_t)roadClass(eb[k].pad) << 13));
                revE[pos].cost = (uint16_t)lroundf(c);
              }
            }
            if ((u & 63) == 0) gnss.poll();
          if ((u & 511) == 0) delay(1);
          }
          free(cursor);
        }
      }

      // Bidirectional weighted A*. Forward searches from start, backward from
      // goal, then they meet. Adaptive weight: exact (1.0) for short trips,
      // slightly greedy (1.15 / 1.20) for longer trips. Two passes:
      // pass 0 exact snapped segment; pass 1 relaxed fallback for small
      // disconnected road pieces (same rule as before).
      int meetNode = -1;
      float meetCost = 1e30f;
      float legD = (float)geo::distM(lat1, lon1, lat2, lon2);
      // Walk must always return the shortest distance. Cycle/Drive may trade
      // a little accuracy for speed on long legs.
      float heurW = (etaMode == 0) ? 1.0f : (legD > 6000.0f ? 1.20f : (legD > 2000.0f ? 1.15f : 1.0f));
      bool tightSeed = snapMargin < 500.0;  // detailed streets: keep the fallback tight
      int16_t *heapArr[2] = {locHeap, locHeapB};
      int16_t *posArr[2] = {locHeapPos, locHeapPosB};
      uint16_t *gArr[2] = {locG, locGB};
      // Heap position also holds the node state: -1 = new, -2 = closed,
      // 0.. = open. This saves two byte arrays (one per search side).
      int hSize[2] = {0, 0};
      // Heuristic on the fly: straight distance to the opposite end. Uses the
      // same local cosine as the route box (fast, no per-node h array).
      const double DEG_M = 111195.0;
      auto distFast = [&](int node, double tLat, double tLon) -> float {
        double dx = (locNodes[node].lon - tLon) * cosMid * DEG_M;
        double dy = (locNodes[node].lat - tLat) * DEG_M;
        return (float)sqrt(dx * dx + dy * dy);
      };
      double hGoalLat = (etaMode == 0) ? lat2 : gLat;
      double hGoalLon = (etaMode == 0) ? lon2 : gLon;
      auto keyVal = [&](int s, int node) -> float {
        return (float)gArr[s][node] + heurW * (s == 0 ? distFast(node, hGoalLat, hGoalLon) : distFast(node, lat1, lon1));
      };
      auto hSwap = [&](int s, int a, int b) {
        int16_t *hp = heapArr[s], *ps = posArr[s];
        int16_t t = hp[a]; hp[a] = hp[b]; hp[b] = t;
        ps[hp[a]] = (int16_t)a; ps[hp[b]] = (int16_t)b;
      };
      auto hUp = [&](int s, int i) {
        int16_t *hp = heapArr[s];
        while (i > 0) {
          int p = (i - 1) >> 1;
          if (keyVal(s, hp[i]) < keyVal(s, hp[p])) { hSwap(s, i, p); i = p; }
          else break;
        }
      };
      auto hDown = [&](int s, int i, int n) {
        int16_t *hp = heapArr[s];
        for (;;) {
          int l = i * 2 + 1, r = l + 1, m = i;
          if (l < n && keyVal(s, hp[l]) < keyVal(s, hp[m])) m = l;
          if (r < n && keyVal(s, hp[r]) < keyVal(s, hp[m])) m = r;
          if (m == i) break;
          hSwap(s, i, m); i = m;
        }
      };
      auto hPop = [&](int s) -> int {
        int16_t *hp = heapArr[s], *ps = posArr[s];
        int top = hp[0];
        hSize[s]--;
        if (hSize[s] > 0) { hp[0] = hp[hSize[s]]; ps[hp[0]] = 0; hDown(s, 0, hSize[s]); }
        ps[top] = -2;
        return top;
      };
      auto hPushNew = [&](int s, int v) {
        int16_t *hp = heapArr[s], *ps = posArr[s];
        int k = hSize[s];
        hp[k] = (int16_t)v; ps[v] = (int16_t)k; hSize[s]++;
        hUp(s, k);
      };
      auto turnExtra = [&](int prev, int u, int next) -> float {
        if (etaMode == 0 || prev < 0 || next < 0) return 0.0f;
        double ax = (locNodes[u].lon - locNodes[prev].lon) * cosMid, ay = locNodes[u].lat - locNodes[prev].lat;
        double bx = (locNodes[next].lon - locNodes[u].lon) * cosMid, by = locNodes[next].lat - locNodes[u].lat;
        double al = sqrt(ax * ax + ay * ay), bl = sqrt(bx * bx + by * by);
        if (al <= 1e-9 || bl <= 1e-9) return 0.0f;
        double cs = (ax * bx + ay * by) / (al * bl);
        if (cs >= 0.866) return 0.0f;
        float tp = etaMode == 2 ? 30.0f : 12.0f;
        return tp * (float)((1.0 - cs) * 0.5);
      };
      for (int pass = 0; pass < 2 && !ok && !forwardOnlyTier; pass++) {
        meetNode = -1; meetCost = 1e30f;
        hSize[0] = hSize[1] = 0;
        for (int i = 0; i < locCnt; i++) {
          locG[i] = locGB[i] = 65535;
          locParent[i] = locParentB[i] = -1;
          locHeapPos[i] = locHeapPosB[i] = -1;
        }
        auto seedSide = [&](int s, int node, float gv) {
          if (node < 0 || gv >= 65534.0f || gv >= (float)gArr[s][node]) return;
          gArr[s][node] = (uint16_t)lroundf(gv);
          if (posArr[s][node] < 0) hPushNew(s, node);
          else hUp(s, posArr[s][node]);
        };
        auto considerMeet = [&](int v) {
          if (locHeapPos[v] == -1 || locHeapPosB[v] == -1) return;
          float c = (float)locG[v] + (float)locGB[v];
          if (c < meetCost) { meetCost = c; meetNode = v; }
        };
        if (pass == 0) {
          seedSide(0, sA, (float)geo::distM(lat1, lon1, locNodes[sA].lat, locNodes[sA].lon));
          if (sB != sA) seedSide(0, sB, (float)geo::distM(lat1, lon1, locNodes[sB].lat, locNodes[sB].lon));
          if (multiGoal && gcN > 0) {
            // Seed the backward search from every nearby goal segment. The
            // seed cost is the short walk from the segment endpoint to the
            // snapped point plus the snap offset to the destination.
            for (int c = 0; c < gcN; c++) {
              int ca = gc[c].a, cb = gc[c].b;
              float fa = (float)geo::distM(gc[c].lat, gc[c].lon, locNodes[ca].lat, locNodes[ca].lon) + gc[c].dist;
              float fb = (float)geo::distM(gc[c].lat, gc[c].lon, locNodes[cb].lat, locNodes[cb].lon) + gc[c].dist;
              seedSide(1, ca, fa);
              seedSide(1, cb, fb);
            }
          } else {
            seedSide(1, gA, (float)geo::distM(lat2, lon2, locNodes[gA].lat, locNodes[gA].lon));
            if (gB != gA) seedSide(1, gB, (float)geo::distM(lat2, lon2, locNodes[gB].lat, locNodes[gB].lon));
          }
        } else {
          // Detailed streets: tight 150 m start seed, exact goal segment.
          // Main roads: old wide start seed and goal within 800 m.
          double sRad = best1 + (tightSeed ? 80.0 : 1800.0);
          double gRad = best2 + 800.0;
          if (tightSeed) { if (sRad > 150.0) sRad = 150.0; }
          else if (sRad > snapMax) sRad = snapMax;
          for (int i = 0; i < locCnt; i++) {
            double sd = geo::distM(lat1, lon1, locNodes[i].lat, locNodes[i].lon);
            if (sd <= sRad) seedSide(0, i, (float)sd);
            if (tightSeed) continue;
            double gd = geo::distM(gLat, gLon, locNodes[i].lat, locNodes[i].lon);
            if (gd <= gRad) seedSide(1, i, (float)geo::distM(lat2, lon2, locNodes[i].lat, locNodes[i].lon));
          }
          if (tightSeed) {
            seedSide(1, gA, (float)geo::distM(lat2, lon2, locNodes[gA].lat, locNodes[gA].lon));
            if (gB != gA) seedSide(1, gB, (float)geo::distM(lat2, lon2, locNodes[gB].lat, locNodes[gB].lon));
          }
        }
        for (int i = 0; i < locCnt; i++) considerMeet(i);
        int iter = 0;
        while (hSize[0] > 0 || hSize[1] > 0) {
          if (meetCost < 1e29f) {
            float tf = hSize[0] > 0 ? keyVal(0, heapArr[0][0]) : 1e30f;
            float tb = hSize[1] > 0 ? keyVal(1, heapArr[1][0]) : 1e30f;
            if (tf + tb >= meetCost) break;
          }
          int s;
          if (hSize[0] == 0) s = 1;
          else if (hSize[1] == 0) s = 0;
          else s = keyVal(0, heapArr[0][0]) <= keyVal(1, heapArr[1][0]) ? 0 : 1;
          int u = hPop(s);
          considerMeet(u);
          if (s == 0) {
            uint16_t edgeCnt = locNodes[u].edgeCnt;
            for (uint16_t done = 0; done < edgeCnt;) {
              uint16_t ec = loadChunk(u, done, eb);
              if (!ec) break;
              done += ec;
              for (uint16_t i = 0; i < ec; i++) {
                int v = findLocal(eb[i].to);
                if (v < 0 || locHeapPos[v] == -2) continue;
                if (!edgeAllowed(eb[i].pad, etaMode)) continue;
                float ng = (float)locG[u] + edgeCostM(eb[i].pad, eb[i].distM, etaMode) + turnExtra(locParent[u], u, v);
                if (ng < (float)locG[v] && ng < 65534.0f) {
                  locG[v] = (uint16_t)lroundf(ng); locParent[v] = (int16_t)u;
                  g_cls[v] = (uint8_t)roadClass(eb[i].pad);
                  if (locHeapPos[v] == -1) hPushNew(0, v); else hUp(0, locHeapPos[v]);
                  considerMeet(v);
                }
              }
            }
          } else if (etaMode == 2) {
            for (uint32_t ri = revOff[u]; ri < revOff[u + 1]; ri++) {
              int p = (int)(revE[ri].from & 0x1FFF);
              if (p < 0 || locHeapPosB[p] == -2) continue;
              float ng = (float)locGB[u] + (float)revE[ri].cost + turnExtra(p, u, locParentB[u]);
              if (ng < (float)locGB[p] && ng < 65534.0f) {
                locGB[p] = (uint16_t)lroundf(ng); locParentB[p] = (int16_t)u;
                g_cls[nLoc + p] = (uint8_t)(revE[ri].from >> 13);
                if (locHeapPosB[p] == -1) hPushNew(1, p); else hUp(1, locHeapPosB[p]);
                considerMeet(p);
              }
            }
          } else {
            // Walk/Cycle: the forward graph has both directions, so outgoing
            // edges from u are also valid predecessors p -> u.
            uint16_t edgeCnt = locNodes[u].edgeCnt;
            for (uint16_t done = 0; done < edgeCnt;) {
              uint16_t ec = loadChunk(u, done, eb);
              if (!ec) break;
              done += ec;
              for (uint16_t i = 0; i < ec; i++) {
                if (!edgeAllowed(eb[i].pad, etaMode)) continue;
                int p = findLocal(eb[i].to);
                if (p < 0 || locHeapPosB[p] == -2) continue;
                float ng = (float)locGB[u] + edgeCostM(eb[i].pad, eb[i].distM, etaMode) + turnExtra(p, u, locParentB[u]);
                if (ng < (float)locGB[p] && ng < 65534.0f) {
                  locGB[p] = (uint16_t)lroundf(ng); locParentB[p] = (int16_t)u;
                  g_cls[nLoc + p] = (uint8_t)roadClass(eb[i].pad);
                  if (locHeapPosB[p] == -1) hPushNew(1, p); else hUp(1, locHeapPosB[p]);
                  considerMeet(p);
                }
              }
            }
          }
          if ((++iter & 31) == 0) {
            gnss.poll();
            if ((iter & 1023) == 0) delay(1);  // let speaker/audio tasks run during routing
          }
        }
        if (meetNode >= 0 && meetCost < 1e29f) ok = true;
      }

      if (ok && meetNode < 0) {
        // Drive forward-only search already built the route in out.
      } else if (ok) {
        out.push_back({(float)sLat, (float)sLon, 0, 0});
        int pCnt = 0, cur = meetNode;
        while (cur >= 0 && pCnt < 2048) {
          g_pathBuf[pCnt++] = (uint16_t)cur;
          cur = locParent[cur];
        }
        for (int i = pCnt - 1; i >= 0; i--)
          out.push_back({locNodes[g_pathBuf[i]].lat, locNodes[g_pathBuf[i]].lon,
                         (uint8_t)(locNodes[g_pathBuf[i]].edgeCnt > 2 ? 1 : 0), g_cls[g_pathBuf[i]]});
        int lastB = meetNode;
        cur = locParentB[meetNode];
        int bCnt = 0;
        while (cur >= 0 && bCnt < 2048) {
          uint8_t bc = g_cls[nLoc + cur];
          out.push_back({locNodes[cur].lat, locNodes[cur].lon, nodeXing(cur), bc});
          lastB = cur; cur = locParentB[cur]; bCnt++;
        }
        // Add the snapped goal point only when the goal segment was reached.
        // A relaxed main-road stop already ends on a road node near the goal.
        bool addedGoal = false;
        if (multiGoal) {
          int bestC = -1;
          float bestSeed = 1e30f;
          for (int c = 0; c < gcN; c++) {
            if (gc[c].a != lastB && gc[c].b != lastB) continue;
            float sd = (float)geo::distM(gc[c].lat, gc[c].lon, locNodes[lastB].lat, locNodes[lastB].lon) + gc[c].dist;
            if (sd < bestSeed) { bestSeed = sd; bestC = c; }
          }
          if (bestC >= 0) {
            out.push_back({gc[bestC].lat, gc[bestC].lon, 0, gc[bestC].cls});
            addedGoal = true;
          }
        }
        if (!addedGoal && (lastB == gA || lastB == gB))
          out.push_back({(float)gLat, (float)gLon, 0});
        cleanRoutePts(out);
        outM = 0;
        for (size_t oi = 1; oi < out.size(); oi++) outM += geo::distM(out[oi - 1].lat, out[oi - 1].lon, out[oi].lat, out[oi].lon);
      } else {
        ok = false;
        routeFailReason = "No connected road";
      }
    }
  }
  free(revE);
  free(revOff);
  free(locNodes); free(locParent); free(locParentB); free(locG); free(locGB);
  free(locHeap); free(locHeapB); free(locHeapPos); free(locHeapPosB);
  return ok;
}

// Route box and retry policy. Short detailed-street legs start in a tight box
// around the two points, so fewer nodes are read from SD and the search is
// faster. If the tight box has no connected road (e.g. a detour around a
// river or one-way streets), it retries once with the old full box.
static bool aStarSeg(File &f, uint32_t nCnt, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &out, double &outM, double snapMargin,
                     bool indexed, uint32_t nodeBase, uint32_t eBase, uint16_t gridN,
                     double gMinLat, double gMaxLat, double gMinLon, double gMaxLon) {
  double d = geo::distM(lat1, lon1, lat2, lon2);
  bool longTier = snapMargin > 1200.0;  // coarse xl roads
  double fullPad = longTier ? 25000.0 : 1500.0;
  double pad = fullPad;
  if (snapMargin <= 500.0) {          // detailed streets
    pad = 350.0 + d * 0.15;
    if (pad > fullPad) pad = fullPad;
  } else if (snapMargin <= 1200.0) {  // main roads
    pad = 900.0 + d * 0.15;
    if (pad > fullPad) pad = fullPad;
  } else {                            // coarse long roads: small box first
    pad = 5000.0 + d * 0.20;
    if (pad > fullPad) pad = fullPad;
  }
  bool ok = aStarSegBox(f, nCnt, lat1, lon1, lat2, lon2, out, outM, snapMargin,
                        indexed, nodeBase, eBase, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon, pad, longTier);
  if (!ok && pad + 1.0 < fullPad) {
    out.clear(); outM = 0;
    ok = aStarSegBox(f, nCnt, lat1, lon1, lat2, lon2, out, outM, snapMargin,
                     indexed, nodeBase, eBase, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon, fullPad, longTier);
  }
  return ok;
}


// Long legs are split into <= 3 km chunks so the A* node budget is enough
// for every chunk. Detailed streets (hi) get one try per chunk; major roads
// (lo) are the fast fallback if a dense box has no connected route.
static bool tryRouteFile(const char *p1, const char *p2, const char *p3, double maxDistM, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm);

// Try one chunk with the detailed street file once.
static bool routeHiChunk(double aLat, double aLon, double bLat, double bLon, std::vector<RoutePt> &sp, double &sm, int depth) {
  (void)depth;
  // Reused buffer: same heap block every reroute, no malloc/free churn.
  static std::vector<RoutePt> cp;
  cp.clear();
  double cm = 0;
  if (tryRouteFile("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", 8000.0, aLat, aLon, bLat, bLon, cp, cm)) {
    if (!sp.empty() && !cp.empty()) sm += geo::distM(sp.back().lat, sp.back().lon, cp.front().lat, cp.front().lon);
    for (const auto &p : cp) sp.push_back(p);
    sm += cm;
    return true;
  }
  // One detailed try per chunk. If dense streets fail, the fast main-road
  // fallback takes over; repeated split retries caused long SD stalls.
  return false;
}

static bool routeChunkedHi(double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm) {
  double d = geo::distM(lat1, lon1, lat2, lon2);
  int parts = (int)ceil(d / 3000.0);
  if (parts < 1) parts = 1;
  double plat = lat1, plon = lon1;
  for (int pi = 1; pi <= parts; pi++) {
    double f = (double)pi / parts;
    double tlat = lat1 + (lat2 - lat1) * f;
    double tlon = lon1 + (lon2 - lon1) * f;
    if (!routeHiChunk(plat, plon, tlat, tlon, sp, sm, 0)) {
      sp.clear();
      sm = 0;
      return false;
    }
    // Start the next piece at the last road point of the previous piece.
    // It is on a road, so the two pieces join without a straight jump.
    if (!sp.empty()) { plat = sp.back().lat; plon = sp.back().lon; }
    else { plat = tlat; plon = tlon; }
  }
  return true;
}

// Route one long-leg chunk with the main-road file. If it fails, split the
// chunk in half and try again (up to 2 splits, about 1 km pieces). Uses an
// explicit stack, not recursion, so routing never eats the task stack.
static bool routeLoChunk(double aLat, double aLon, double bLat, double bLon, std::vector<RoutePt> &sp, double &sm, int depth) {
  struct LoSeg { double aLat, aLon, bLat, bLon; int depth; };
  static LoSeg stk[16];
  static std::vector<RoutePt> cp;
  int nStk = 0;
  stk[nStk++] = {aLat, aLon, bLat, bLon, depth};
  while (nStk > 0) {
    LoSeg sg = stk[--nStk];
    cp.clear();
    double cm = 0;
    if (tryRouteFile("/map/roads/roads_lo.bin", "/map/roads_lo.bin", "/map/roads.bin", 100000.0, sg.aLat, sg.aLon, sg.bLat, sg.bLon, cp, cm)) {
      if (!sp.empty() && !cp.empty()) sm += geo::distM(sp.back().lat, sp.back().lon, cp.front().lat, cp.front().lon);
      for (const auto &p : cp) sp.push_back(p);
      sm += cm;
      continue;
    }
    if (sg.depth >= 2) return false;
    if (nStk + 2 > 16) return false;
    double mLat = (sg.aLat + sg.bLat) * 0.5, mLon = (sg.aLon + sg.bLon) * 0.5;
    // Push right half first, so the left half is routed first (keeps order).
    stk[nStk++] = {mLat, mLon, sg.bLat, sg.bLon, sg.depth + 1};
    stk[nStk++] = {sg.aLat, sg.aLon, mLat, mLon, sg.depth + 1};
  }
  return true;
}

static bool routeChunkedLo(double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm) {
  double d = geo::distM(lat1, lon1, lat2, lon2);
  int parts = (int)ceil(d / 4000.0);
  if (parts < 1) parts = 1;
  double plat = lat1, plon = lon1;
  for (int pi = 1; pi <= parts; pi++) {
    double f = (double)pi / parts;
    double tlat = lat1 + (lat2 - lat1) * f;
    double tlon = lon1 + (lon2 - lon1) * f;
    if (!routeLoChunk(plat, plon, tlat, tlon, sp, sm, 0)) {
      sp.clear();
      sm = 0;
      return false;
    }
    // Join on the road when the last road point is near the cut point:
    // the next piece starts there, not at the straight-line cut point.
    double jd = sp.empty() ? 1e9 : geo::distM(sp.back().lat, sp.back().lon, tlat, tlon);
    if (jd <= 500.0) { plat = sp.back().lat; plon = sp.back().lon; }
    else { plat = tlat; plon = tlon; }
  }
  return true;
}

static double routeLenM(const std::vector<RoutePt> &sp) {
  double m = 0;
  for (size_t i = 1; i < sp.size(); i++) m += geo::distM(sp[i - 1].lat, sp[i - 1].lon, sp[i].lat, sp[i].lon);
  return m;
}

static bool stitchHiEnds(std::vector<RoutePt> &sp, double &sm, double lat1, double lon1, double lat2, double lon2) {
  if (sp.size() < 4) return false;
  bool changed = false;
  // --- prefix ---
  size_t p1 = 0;
  double acc = 0;
  for (size_t i = 1; i < sp.size(); i++) {
    acc += geo::distM(sp[i - 1].lat, sp[i - 1].lon, sp[i].lat, sp[i].lon);
    if (acc >= 1200.0) { p1 = i; break; }
  }
  if (p1 >= 1 && p1 + 1 < sp.size()) {
    double d = geo::distM(lat1, lon1, sp[p1].lat, sp[p1].lon);
    if (d > 150.0 && d <= 6000.0) {
      static std::vector<RoutePt> hp;
      static std::vector<RoutePt> ns;
      hp.clear();
      double hm = 0;
      if (tryRouteFile("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", 6000.0, lat1, lon1, sp[p1].lat, sp[p1].lon, hp, hm) && hp.size() >= 2 &&
          geo::distM(hp.back().lat, hp.back().lon, sp[p1].lat, sp[p1].lon) <= 200.0) {
        ns.clear();
        ns.reserve(hp.size() + sp.size() - p1);
        for (const auto &p : hp) ns.push_back(p);
        for (size_t i = p1 + 1; i < sp.size(); i++) ns.push_back(sp[i]);
        sp.swap(ns);
        changed = true;
      }
    }
  }
  // --- suffix ---
  size_t p2 = sp.size() - 1;
  acc = 0;
  for (size_t i = sp.size() - 1; i > 0; i--) {
    acc += geo::distM(sp[i].lat, sp[i].lon, sp[i - 1].lat, sp[i - 1].lon);
    if (acc >= 1200.0) { p2 = i - 1; break; }
  }
  if (p2 + 1 < sp.size() && p2 >= 1) {
    double d = geo::distM(sp[p2].lat, sp[p2].lon, lat2, lon2);
    if (d > 150.0 && d <= 6000.0) {
      static std::vector<RoutePt> hp;
      static std::vector<RoutePt> ns;
      hp.clear();
      double hm = 0;
      if (tryRouteFile("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", 6000.0, sp[p2].lat, sp[p2].lon, lat2, lon2, hp, hm) && hp.size() >= 2 &&
          geo::distM(hp.back().lat, hp.back().lon, lat2, lon2) <= 200.0) {
        ns.clear();
        ns.reserve(p2 + 1 + hp.size());
        for (size_t i = 0; i <= p2; i++) ns.push_back(sp[i]);
        for (size_t i = 1; i < hp.size(); i++) ns.push_back(hp[i]);
        sp.swap(ns);
        changed = true;
      }
    }
  }
  if (changed) sm = routeLenM(sp);
  return changed;
}

static bool tryRouteFile(const char *p1, const char *p2, const char *p3, double maxDistM, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm) {
  if (!sdOk) { routeFailReason = "No SD"; return false; }
  const char *tier = strstr(p1, "_hi.bin") ? "hi" : (strstr(p1, "_lo.bin") ? "lo" : (strstr(p1, "_xl.bin") ? "xl" : ""));
  const char *path = tier[0] ? pickRoadFileTier(tier, lat1, lon1, lat2, lon2) : nullptr;
  if (!path) {
    if (SD.exists(p1)) path = p1;
    else if (p2 && SD.exists(p2)) path = p2;
    else if (p3 && SD.exists(p3)) path = p3;
  }
  if (!path) { routeFailReason = "No road file"; return false; }
  if (geo::distM(lat1, lon1, lat2, lon2) > maxDistM) { routeFailReason = "Too far for roads"; return false; }
  File f = SD.open(path, FILE_READ);
  if (!f) { routeFailReason = "Cannot open road file"; return false; }
  char mg[4]; uint32_t nCnt = 0, eCnt = 0;
  bool ok = false;
  bool haveMagic = f.read((uint8_t *)mg, 4) == 4;
  bool is03 = haveMagic && !memcmp(mg, "RD03", 4);
  bool magicOk = haveMagic && (is03 || !memcmp(mg, "RD01", 4) || !memcmp(mg, "RD02", 4));
  if (magicOk) {
    f.read((uint8_t *)&nCnt, 4); f.read((uint8_t *)&eCnt, 4);
    // RD03 files have a grid index and are read by cell, so big country
    // packs (millions of nodes) work. Old RD01/RD02 files load every node.
    if (nCnt > 0 && nCnt <= 40000000 && (is03 || nCnt <= 500000)) {
      double snapMargin = (strstr(path, "_xl.bin") != nullptr) ? 6000.0 : ((strstr(path, "_hi.bin") != nullptr) ? 450.0 : 1200.0);
      uint32_t nodeBase = 12, eBase = 12 + nCnt * 16;
      bool indexed = false;
      uint16_t gridN = 0;
      double gMinLat = 0, gMaxLat = 0, gMinLon = 0, gMaxLon = 0;
      if (is03) {
        uint16_t gn = 0, res = 0;
        float a0 = 0, a1 = 0, o0 = 0, o1 = 0;
        if (f.read((uint8_t *)&gn, 2) == 2 && f.read((uint8_t *)&res, 2) == 2 &&
            f.read((uint8_t *)&a0, 4) == 4 && f.read((uint8_t *)&a1, 4) == 4 &&
            f.read((uint8_t *)&o0, 4) == 4 && f.read((uint8_t *)&o1, 4) == 4 &&
            gn >= 1 && gn <= 1024 && a1 > a0 && o1 > o0) {
          gridN = gn; gMinLat = a0; gMaxLat = a1; gMinLon = o0; gMaxLon = o1;
          nodeBase = 32 + (uint32_t)(gridN * gridN + 1) * 4;
          eBase = nodeBase + nCnt * 16;
          indexed = true;
        } else routeFailReason = "Bad road index";
      }
      if (!is03 || indexed)
        ok = aStarSeg(f, nCnt, lat1, lon1, lat2, lon2, sp, sm, snapMargin, indexed, nodeBase, eBase, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon);
    }
    else { routeFailReason = "Bad road header"; ok = false; }
  } else routeFailReason = "Bad road header";
  f.close();
  return ok;
}

// One coarse (xl) piece. Tries the piece, then splits a failed piece in
// halves (up to 3 times, about 2 km at the smallest) with an explicit stack.
// Dense city streets need the smaller box to fit the node budget. A
// sub-piece starts at the last road point when it is near the cut point, so
// the parts join on a road. Only failed pieces pay for the extra tries.
static bool routeXlChunk(double aLat, double aLon, double bLat, double bLon, std::vector<RoutePt> &sp, double &sm) {
  struct XlSeg { double aLat, aLon, bLat, bLon; int depth; };
  static XlSeg stk[16];
  static std::vector<RoutePt> acc;
  static std::vector<RoutePt> cp;
  acc.clear();
  double accM = 0;
  int nStk = 0;
  stk[nStk++] = {aLat, aLon, bLat, bLon, 0};
  while (nStk > 0) {
    XlSeg sg = stk[--nStk];
    cp.clear();
    double cm = 0;
    double sLat = sg.aLat, sLon = sg.aLon;
    if (!acc.empty() && geo::distM(acc.back().lat, acc.back().lon, sLat, sLon) <= 6000.0) {
      sLat = acc.back().lat; sLon = acc.back().lon;
    }
    if (tryRouteFile("/map/roads/roads_xl.bin", "/map/roads/roads_xl.bin", "/map/roads/roads.bin", 1000000.0, sLat, sLon, sg.bLat, sg.bLon, cp, cm)) {
      if (!acc.empty() && !cp.empty()) accM += geo::distM(acc.back().lat, acc.back().lon, cp.front().lat, cp.front().lon);
      for (const auto &p : cp) acc.push_back(p);
      accM += cm;
      continue;
    }
    if (sg.depth >= 3 || nStk + 2 > 16) return false;
    double mLat = (sg.aLat + sg.bLat) * 0.5, mLon = (sg.aLon + sg.bLon) * 0.5;
    // Push right half first, so the left half is routed first (keeps order).
    stk[nStk++] = {mLat, mLon, sg.bLat, sg.bLon, sg.depth + 1};
    stk[nStk++] = {sg.aLat, sg.aLon, mLat, mLon, sg.depth + 1};
  }
  if (acc.empty()) return false;
  if (!sp.empty()) sm += geo::distM(sp.back().lat, sp.back().lon, acc.front().lat, acc.front().lon);
  for (const auto &p : acc) sp.push_back(p);
  sm += accM;
  return true;
}

// Coarse long-distance tier (pack file <id>_xl.bin): motorway/trunk/primary
// roads only. Drive legs over 120 km are split into <= 30 km pieces (each
// search keeps its route cost under the 65 km uint16 limit), up to 1000 km.
// Each piece uses a forward-only search (no reverse table), so it reads far
// less from the SD card. Each piece starts on the road where the last piece
// ended. Detailed streets near both ends are stitched on later by stitchHiEnds.
static bool routeChunkedXl(double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm) {
  if (etaMode != 2) return false;  // Drive only (coarse tier has motorways/A-roads)
  double d = geo::distM(lat1, lon1, lat2, lon2);
  int parts = (int)ceil(d / 30000.0);
  if (parts < 1) parts = 1;
  double plat = lat1, plon = lon1;
  for (int pi = 1; pi <= parts; pi++) {
    double f = (double)pi / parts;
    double tlat = lat1 + (lat2 - lat1) * f;
    double tlon = lon1 + (lon2 - lon1) * f;
    if (!routeXlChunk(plat, plon, tlat, tlon, sp, sm)) {
      // Fallback: the main-road file (uk_lo) for this piece. The coarse
      // tier has motorways and A-roads only; lo adds the other main roads
      // and bridges. Use local vectors so a failed fallback keeps the
      // pieces already routed once it is cleared here.
      static std::vector<RoutePt> lp;
      lp.clear();
      double lm = 0;
      if (!routeChunkedLo(plat, plon, tlat, tlon, lp, lm) || lp.empty()) {
        sp.clear();
        sm = 0;
        return false;
      }
      if (!sp.empty()) sm += geo::distM(sp.back().lat, sp.back().lon, lp.front().lat, lp.front().lon);
      for (const auto &p : lp) sp.push_back(p);
      sm += lm;
    }
    if (!sp.empty()) { plat = sp.back().lat; plon = sp.back().lon; }
    else { plat = tlat; plon = tlon; }
  }
  return true;
}

static void releaseVoiceBuf() {
  if (voiceBuf && !M5Cardputer.Speaker.isPlaying()) { free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0; }
}

static void calcRoute() {
  releaseVoiceBuf();  // give the heap to routing, not to a finished voice clip
  modeReplanPending = false;
  activeRoute.clear(); activeRouteKm = 0.0; activeRouteIsStreet = false;
  routeLegEnds.clear(); navProgSeg = 0;
  destSide = 0;
  if (waypoints.empty()) return;
  // Always start from the current GPS fix when it is valid. vLat/vLon can
  // point at the destination or the map crosshair, so using them here made
  // rerouting plan from the wrong place.
  double cLat = vLat, cLon = vLon;
  if (motion.live()) { cLat = motion.lat(); cLon = motion.lon(); }
  else if (!havePos(cLat, cLon) && homeValid) { cLat = homeLat; cLon = homeLon; }
  lastRouteLat = cLat; lastRouteLon = cLon;

  activeRoute.push_back({(float)cLat, (float)cLon, 0});
  bool allSt = true;
  // One route buffer for every leg and reroute; its capacity is kept.
  static std::vector<RoutePt> sp;
  for (const auto &w : waypoints) {
    sp.clear(); double sm = 0.0;
    // 1. Short leg (<= 5 km): detailed local streets (roads_hi.bin).
    // 2. Long leg (<= 20 km): detailed streets in <= 3 km chunks.
    // 3. Fallback: major roads (roads_lo.bin) in <= 4 km chunks up to 120 km,
    //    then detailed streets at the start and end ~1.2 km.
    double legM = geo::distM(cLat, cLon, w.lat, w.lon);
    bool okLeg = false;
    if (legM <= 5000.0)
      okLeg = tryRouteFile("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", 5000.0, cLat, cLon, w.lat, w.lon, sp, sm);
    // A direct short leg can fail in busy streets (node limit). Try detailed
    // streets in chunks before falling back to major roads (which jump).
    // Skip the retry when a short leg is already one chunk: it would just
    // read the same dense box again before falling back to major roads.
    if (!okLeg && legM > 3000.0 && legM <= 20000.0)
      okLeg = routeChunkedHi(cLat, cLon, w.lat, w.lon, sp, sm);
    if (!okLeg && legM <= 120000.0) {
      okLeg = routeChunkedLo(cLat, cLon, w.lat, w.lon, sp, sm);
      if (okLeg && legM > 5000.0) stitchHiEnds(sp, sm, cLat, cLon, w.lat, w.lon);
    }
    // 4. Very long leg (pack files only): coarse motorway/A-road tier in
    //    <= 20 km chunks, up to 1000 km. Detailed streets near both ends.
    if (!okLeg && legM > 20000.0 && legM <= 1000000.0) {
      okLeg = routeChunkedXl(cLat, cLon, w.lat, w.lon, sp, sm);
      if (okLeg) stitchHiEnds(sp, sm, cLat, cLon, w.lat, w.lon);
    }
    if (okLeg) {
      for (const auto &p : sp) activeRoute.push_back(p);
      activeRouteKm += sm / 1000.0;
      // End the leg on the road, not on the raw waypoint: a stop in a park
      // or a field would add a long spike off the road.
      if (!sp.empty()) { cLat = sp.back().lat; cLon = sp.back().lon; }
    } else {
      allSt = false;
      activeRouteKm += geo::distM(cLat, cLon, w.lat, w.lon) / 1000.0;
      activeRoute.push_back({(float)w.lat, (float)w.lon, 0});
      cLat = w.lat; cLon = w.lon;
    }
    // Which side of the final road is the stop on? Use the last road segment.
    destSide = 0;
    if (okLeg && sp.size() >= 2) {
      double cosG = cos(geo::d2r(w.lat));
      double ax = (sp.back().lon - sp[sp.size() - 2].lon) * cosG, ay = sp.back().lat - sp[sp.size() - 2].lat;
      double bx = (w.lon - sp.back().lon) * cosG, by = w.lat - sp.back().lat;
      double al = sqrt(ax * ax + ay * ay), bl = sqrt(bx * bx + by * by);
      if (al * 111320.0 > 1.0 && bl * 111320.0 > 2.0) {
        double sn = (ax * by - ay * bx) / (al * bl);
        if (sn > 0.15) destSide = -1;       // left of travel
        else if (sn < -0.15) destSide = 1;  // right of travel
      }
    }
    routeLegEnds.push_back((uint32_t)(activeRoute.size() - 1));
  }
  activeRouteIsStreet = allSt;
  activeRouteMode = activeRoute.size() >= 2 ? etaMode : -1;
  pinValid = true; pinLat = waypoints.back().lat; pinLon = waypoints.back().lon;
  strncpy(pinName, waypoints.back().name, 63);
  if (activeRoute.size() >= 2) voiceEtaNext = 0;  // announce the ETA for the new route
  // The plan was made from the position at the start of routing work. The
  // user may have moved since then, so do not call them off route at once.
  offRouteHoldMs = millis() + 12000;
  navBeepTurnId = -1;
}

// Re-plan the rest of the route from the current position. Keep the old
// street route if the new plan fails (never downgrade to a straight line).
static bool replanRest() {
  // Swap the old route into a spare buffer instead of copying it. Both
  // buffers are kept and reused, so a reroute does not allocate and free a
  // new route block each time (less heap fragmentation on long trips).
  static std::vector<RoutePt> routeBackup;
  routeBackup.clear();
  routeBackup.swap(activeRoute);
  double oldKm = activeRouteKm;
  bool oldSt = activeRouteIsStreet;
  // Drop stop waypoints already passed, so a reroute does not send the
  // user back to an earlier stop.
  size_t passed = 0;
  while (passed + 1 < waypoints.size() && passed < routeLegEnds.size() &&
         navProgSeg >= (int)routeLegEnds[passed]) passed++;
  if (passed > 0) {
    waypoints.erase(waypoints.begin(), waypoints.begin() + passed);
    if (wptSel >= (int)passed) wptSel -= (int)passed; else wptSel = 0;
    saveWpts();
  }
  calcRoute();
  if (oldSt && !activeRouteIsStreet) {
    activeRoute.swap(routeBackup);
    activeRouteKm = oldKm;
    activeRouteIsStreet = oldSt;
    return false;
  }
  if (oldSt) {
    showToast("Route updated");
    if (voiceOn && !M5Cardputer.Speaker.isPlaying()) M5Cardputer.Speaker.tone(1800, 120);
  }
  voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceAlmost = false; voiceKick = true;
  return true;
}

static void setReplanFromLen() {
  if (activeRouteKm > 100.0) replanNextM = 50000.0;
  else if (activeRouteKm > 20.0) replanNextM = 20000.0;
  else if (activeRouteKm > 10.0) replanNextM = 10000.0;
  else if (activeRouteKm > 5.5) replanNextM = 5000.0;
  else replanNextM = 0.0;
}
static void mapDeltaToScreen(double dx, double dy, double &fx, double &fy) {
  fx = SCR_W / 2.0 + dx;
  fy = MAP_H / 2.0 + dy;
}

static bool worldToScreen(double lat, double lon, int z, double cx, double cy, int &sx, int &sy) {
  double dl, dn, wx, wy;
  toDisp(lat, lon, z, dl, dn);
  geo::latLonToWorld(dl, dn, z, wx, wy);
  double n = geo::worldSize(z);
  double dx = wx - cx;
  if (dx > n / 2) dx -= n;
  if (dx < -n / 2) dx += n;
  double fx, fy;
  mapDeltaToScreen(dx, wy - cy, fx, fy);
  if (fx < -2000 || fx > 2000 || fy < -2000 || fy > 2000) return false;
  sx = (int)lround(fx); sy = (int)lround(fy);
  return true;
}

static void drawScaleBar(int z, double lat) {
  double mpp = geo::metersPerPixel(lat, z);
  static const double steps[] = {2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000,
                                 100000, 200000, 500000, 1000000, 2000000};
  double len = steps[0];
  if (ukUnits) {
    static const double usteps[] = {4.572, 9.144, 18.288, 45.72, 91.44, 182.88, 457.2, 914.4,
                                    1609.344, 3218.688, 8046.72, 16093.44, 32186.88, 80467.2,
                                    160934.4, 321868.8, 804672.0, 1609344.0};
    len = usteps[0];
    for (double s : usteps) if (s / mpp <= 60) len = s;
  } else {
    for (double s : steps) if (s / mpp <= 60) len = s;
  }
  int px = (int)(len / mpp);
  int x = 4, y = MAP_H - 5;
  uint16_t bg = darkNow ? 0x2104 : 0xFFFF, fg = darkNow ? 0xC618 : 0x0000;
  view.fillSmoothRoundRect(x - 3, y - 11, px + 46, 14, 4, bg);
  view.drawRoundRect(x - 3, y - 11, px + 46, 14, 4, darkNow ? 0x39E7 : 0xC618);
  view.drawFastHLine(x, y, px, fg);
  view.drawFastVLine(x, y - 3, 4, fg);
  view.drawFastVLine(x + px, y - 3, 4, fg);
  char s[24];
  if (ukUnits) {
    if (len < 1609.344) sprintf(s, "%dyd", (int)lround(len / 0.9144));
    else sprintf(s, "%dmi", (int)lround(len / 1609.344));
  } else if (len >= 1000) sprintf(s, "%dkm", (int)(len / 1000)); else sprintf(s, "%dm", (int)len);
  view.setFont(&fonts::Font0);
  view.setTextColor(fg);
  view.setCursor(x + px + 3, y - 10);
  view.print(s);
}

static void drawHouse(int x, int y, uint16_t c) {
  view.fillTriangle(x - 7, y - 7, x + 7, y - 7, x, y - 14, c);
  view.fillRect(x - 5, y - 7, 11, 7, c);
  view.fillRect(x - 1, y - 4, 3, 4, 0xFFFF);
  view.drawTriangle(x - 7, y - 7, x + 7, y - 7, x, y - 14, 0xFFFF);
}

static void drawMarker(int sx, int sy, bool live) {
  uint16_t c = live ? C_ME : C_DIM;
  if (live && motion.speedKmh() > 3.0f) {
    float a = geo::d2r(motion.headingDeg());
    float s = sinf(a), co = cosf(a);
    auto P = [&](float fx, float fy, int &ox, int &oy) {
      ox = sx + (int)lroundf(fx * co + fy * s);
      oy = sy + (int)lroundf(fx * s - fy * co);
    };
    int x0, y0, x1, y1, x2, y2;
    P(0, 8, x0, y0); P(-5, -5, x1, y1); P(5, -5, x2, y2);
    view.fillTriangle(x0, y0, x1, y1, x2, y2, c);
    view.drawTriangle(x0, y0, x1, y1, x2, y2, 0xFFFF);
  } else {
    view.fillCircle(sx, sy, 4, c);
    view.drawCircle(sx, sy, 5, 0xFFFF);
  }
}

static void drawMapView() {
  int z = mapZ(vLevel);
  double dl, dn, cx, cy;
  toDisp(vLat, vLon, z, dl, dn);
  geo::latLonToWorld(dl, dn, z, cx, cy);
  if (mapRenderer.render(view, cx, cy, z)) mapRenderer.render(view, cx, cy, z);  // bad tile: draw once more


  int px = 0, py = 0;
  bool hasPrev = false;
  for (int i = 0; trailOn && i < trailCnt; i++) {
    const TrailPt &p = trail[(trailHead - trailCnt + i + TRAIL_N) % TRAIL_N];
    int sx, sy;
    if (!worldToScreen(p.lat, p.lon, z, cx, cy, sx, sy)) { hasPrev = false; continue; }
    if (hasPrev && abs(sx - px) < 400 && abs(sy - py) < 400) {
      view.drawLine(px, py, sx, sy, C_TRAIL);
      view.drawLine(px, py + 1, sx, sy + 1, C_TRAIL);
    }
    px = sx; py = sy; hasPrev = true;
  }


  if (homeValid) {
    int hx, hy;
    bool ok = worldToScreen(homeLat, homeLon, z, cx, cy, hx, hy);
    if (ok && hx >= 0 && hx < SCR_W && hy >= 8 && hy < MAP_H + 6) {
      drawHouse(hx, hy, C_HOME);
    } else {

      double ml, mn;
      if (!havePos(ml, mn)) { ml = vLat; mn = vLon; }
      double hl, hn, hwx, hwy;
      toDisp(homeLat, homeLon, z, hl, hn);
      geo::latLonToWorld(hl, hn, z, hwx, hwy);
      double n = geo::worldSize(z), dx = hwx - cx, dy = hwy - cy;
      if (dx > n / 2) dx -= n;
      if (dx < -n / 2) dx += n;
      double sfx, sfy;
      mapDeltaToScreen(dx, dy, sfx, sfy);
      double sdx = sfx - SCR_W / 2.0, sdy = sfy - MAP_H / 2.0;
      double hw = SCR_W / 2.0 - 12, hh = MAP_H / 2.0 - 12;
      double k = fmin(hw / fmax(fabs(sdx), 1e-9), hh / fmax(fabs(sdy), 1e-9));
      int ex = SCR_W / 2 + (int)(sdx * k), ey = MAP_H / 2 + (int)(sdy * k);
      drawHouse(ex, ey + 7, C_HOME);
      char d[20];
      fmtDist((float)gcKm(ml, mn, homeLat, homeLon), d);
      view.setFont(&fonts::Font0);
      int w = view.textWidth(d);
      int tx = ex - w / 2;
      if (tx < 1) tx = 1;
      if (tx + w > SCR_W - 1) tx = SCR_W - 1 - w;
      int ty = ey + 9 > MAP_H - 13 ? ey - 22 : ey + 9;
      view.fillRect(tx - 1, ty, w + 2, 13, darkNow ? 0x10A2 : 0xFFFF);
      view.setTextColor(C_HOME);
      view.setCursor(tx, ty);
      view.print(d);
    }
  }


  if (!activeRoute.empty()) {
    uint16_t rc = activeRouteIsStreet ? (darkNow ? 0x07E0 : 0x05E0) : (darkNow ? 0x07FF : 0x041F);
    int rpx = 0, rpy = 0;
    bool rpValid = false;
    size_t first = 0;
    double mLat, mLon, sLat = 0, sLon = 0;
    if (activeRoute.size() >= 2 && havePos(mLat, mLon)) {
      size_t lastSeg = activeRoute.size() - 2;
      size_t from = (size_t)(navProgSeg > 3 ? navProgSeg - 3 : 0);
      if (from > lastSeg) from = lastSeg;
      size_t seg = from;
      double bestD = 1e18;
      for (size_t i = from; i <= lastSeg; i++) {
        double plat, plon, pd;
        closestPtOnSeg(mLat, mLon, activeRoute[i].lat, activeRoute[i].lon,
                       activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
        if (pd < bestD - 0.05 || (pd <= bestD + 0.05 && i < seg)) {
          bestD = pd; seg = i; sLat = plat; sLon = plon;
        }
      }
      if ((int)seg > navProgSeg) navProgSeg = (int)seg;
      int sx, sy;
      if (worldToScreen(sLat, sLon, z, cx, cy, sx, sy)) { rpx = sx; rpy = sy; rpValid = true; }
      first = seg + 1;
    }
    // Dark casing under the bright line so the route stands out on tiles.
    uint16_t caseCol = darkNow ? 0x0000 : 0x2124;
    for (int pass = 0; pass < 2; pass++) {
      int px = rpx, py = rpy;
      bool pv = rpValid;
      uint16_t col = pass == 0 ? caseCol : rc;
      for (size_t i = first; i < activeRoute.size(); i++) {
        int sx, sy;
        if (!worldToScreen(activeRoute[i].lat, activeRoute[i].lon, z, cx, cy, sx, sy)) { pv = false; continue; }
        if (pv) {
          if (pass == 0) {
            view.drawLine(px - 1, py, sx - 1, sy, col);
            view.drawLine(px + 1, py, sx + 1, sy, col);
            view.drawLine(px, py - 1, sx, sy - 1, col);
            view.drawLine(px, py + 1, sx, sy + 1, col);
          } else {
            view.drawLine(px, py, sx, sy, col);
            view.drawLine(px, py + 1, sx, sy + 1, col);
            view.drawLine(px + 1, py, sx + 1, sy, col);
          }
        }
        px = sx; py = sy; pv = true;
      }
    }
  }
  for (size_t i = 0; i < waypoints.size(); i++) {
    int wx, wy; if (worldToScreen(waypoints[i].lat, waypoints[i].lon, z, cx, cy, wx, wy)) {
      view.fillCircle(wx, wy, 5, 0xF81F); view.setFont(&fonts::Font0); view.setTextColor(0xFFFF); view.setCursor(wx - 2, wy - 5); view.printf("%d", (int)i + 1);
    }
  }
  if (pinValid) {
    int sx, sy;
    if (worldToScreen(pinLat, pinLon, z, cx, cy, sx, sy)) {
      view.fillTriangle(sx - 4, sy - 8, sx + 4, sy - 8, sx, sy, 0x041F);
      view.fillCircle(sx, sy - 10, 5, 0x041F);
      view.fillCircle(sx, sy - 10, 2, 0xFFFF);
      view.setFont(&fonts::Font0);
      char lb[48];
      fitText(view, pinName, 110, lb, sizeof(lb));
      int w = view.textWidth(lb);
      int lx = sx + 8, ly = sy - 17;
      if (lx + w > SCR_W - 2) lx = sx - 8 - w;
      view.fillRect(lx - 1, ly, w + 2, 14, darkNow ? 0x10A2 : 0xFFFF);
      view.setTextColor(darkNow ? 0x5D1F : 0x041F);
      view.setCursor(lx, ly + 1);
      view.print(lb);
    }
  }


  // Destination pointer on the screen edge when the stop or pin is off-screen.
  if (!waypoints.empty() || pinValid) {
    double dLat, dLon;
    if (!waypoints.empty()) { dLat = waypoints.back().lat; dLon = waypoints.back().lon; }
    else { dLat = pinLat; dLon = pinLon; }
    int dx0, dy0;
    bool on = worldToScreen(dLat, dLon, z, cx, cy, dx0, dy0);
    if (!on || dx0 < 8 || dx0 > SCR_W - 9 || dy0 < 12 || dy0 > MAP_H - 8) {
      double dlD, dnD, dwx, dwy;
      toDisp(dLat, dLon, z, dlD, dnD);
      geo::latLonToWorld(dlD, dnD, z, dwx, dwy);
      double n = geo::worldSize(z), ddx = dwx - cx, ddy = dwy - cy;
      if (ddx > n / 2) ddx -= n;
      if (ddx < -n / 2) ddx += n;
      double sfx, sfy;
      mapDeltaToScreen(ddx, ddy, sfx, sfy);
      double sdx = sfx - SCR_W / 2.0, sdy = sfy - MAP_H / 2.0;
      double hw = SCR_W / 2.0 - 12, hh = MAP_H / 2.0 - 11;
      double k = fmin(hw / fmax(fabs(sdx), 1e-9), hh / fmax(fabs(sdy), 1e-9));
      double ex = SCR_W / 2.0 + sdx * k, ey = MAP_H / 2.0 + sdy * k;
      double a = atan2(sdy, sdx), ca = cos(a), sa = sin(a);
      int tx = (int)lround(ex + ca * 7.0), ty = (int)lround(ey + sa * 7.0);
      int b1x = (int)lround(ex - ca * 5.0 - sa * 5.0), b1y = (int)lround(ey - sa * 5.0 + ca * 5.0);
      int b2x = (int)lround(ex - ca * 5.0 + sa * 5.0), b2y = (int)lround(ey - sa * 5.0 - ca * 5.0);
      view.fillTriangle(tx, ty, b1x, b1y, b2x, b2y, H_ACCENT);
      view.drawTriangle(tx, ty, b1x, b1y, b2x, b2y, 0xFFFF);
    }
  }

  double ml, mn;
  if (havePos(ml, mn)) {
    int sx, sy;
    if (worldToScreen(ml, mn, z, cx, cy, sx, sy)) drawMarker(sx, sy, motion.live());
  }

  if (!follow) {
    int x = SCR_W / 2, y = MAP_H / 2;
    uint16_t cc = darkNow ? 0xFFFF : 0x0000;
    view.drawFastHLine(x - 6, y, 13, cc);
    view.drawFastVLine(x, y - 6, 13, cc);
  }
  drawScaleBar(z, vLat);

  if (!mapRenderer.drewAny) {
    view.setFont(&fonts::Font0);
    view.fillRect(20, MAP_H / 2 - 18, SCR_W - 40, 30, 0x0000);
    view.setTextColor(C_BAD);
    view.setCursor(26, MAP_H / 2 - 15);
    view.print(sdOk ? "No map data. Del: home menu" : "SD card not found. Reinsert it");
  }


  if (mapRenderer.lastSourceZ >= 0 && mapRenderer.lastSourceZ < z) {
    view.setFont(&fonts::Font0);
    char s[32];
    sprintf(s, "Upscaled (data to Z%d)", mapRenderer.lastSourceZ);
    int w = view.textWidth(s);
    view.fillRect(SCR_W - w - 4, 1, w + 4, 14, 0x0000);
    view.setTextColor(C_WARN);
    view.setCursor(SCR_W - w - 2, 2);
    view.print(s);
  }
}


// Equirectangular projection from PROGMEM Natural Earth lines. Fast integer
// drawing and bounding-box skipping keep world view quick on the ESP32-S3.
static void clampAtlasCenter() {
  // vLat is the place I want to see (kept across zoom out/in). Only the
  // drawing centre is clamped, so a world view does not erase my latitude.
  if (vLat > 85.0) vLat = 85.0;
  if (vLat < -85.0) vLat = -85.0;
  vLon = geo::wrapLon(vLon);
}

static inline double atlasDisplayLat() {
  int32_t tr = atlasLatRange(vLevel);
  double maxLat = 90.0 - (tr / 200.0);
  if (maxLat < 0) maxLat = 0;
  double la = vLat;
  if (la > maxLat) la = maxLat;
  if (la < -maxLat) la = -maxLat;
  return la;
}

static bool atlasXY(double la, double lo, float &x, float &y) {
  int32_t lr = atlasLonRange(vLevel), tr = atlasLatRange(vLevel);
  double dl = lo - vLon;
  while (dl > 180.0) dl -= 360.0;
  while (dl < -180.0) dl += 360.0;
  x = SCR_W * 0.5f + (float)(dl * 100.0 * SCR_W / lr);
  y = MAP_H * 0.5f - (float)((la - atlasDisplayLat()) * 100.0 * MAP_H / tr);
  return fabs(la) <= 90.0 && x >= -12 && x <= SCR_W + 12 && y >= -12 && y <= MAP_H + 12;
}

static inline void atlasProjCD(int latCD, int lonCD, int cxCD, int cyCD, int lonR, int latR, int &sx, int &sy) {
  int dl = lonCD - cxCD;
  while (dl > 18000) dl -= 36000;
  while (dl < -18000) dl += 36000;
  sx = SCR_W / 2 + (int)(((long)dl * SCR_W) / lonR);
  sy = MAP_H / 2 - (int)(((long)(latCD - cyCD) * MAP_H) / latR);
}

// Fill closed atlas polygons (land and lakes) with horizontal scanlines.
static void drawAtlasFill(const int16_t *data, int totalVals, uint16_t color, int cxCD, int cyCD, int lonR, int latR) {
  int idx = 0;
  const int halfLon = lonR / 2, halfLat = latR / 2;
  float xs[96];
  while (idx < totalVals) {
    int16_t v = (int16_t)pgm_read_word(&data[idx]);
    if (v == 0x7FFF) {
      idx++;
      if (idx >= totalVals) break;
      if ((int16_t)pgm_read_word(&data[idx]) == 0x7FFF) break;
      continue;
    }
    if (v != 0x7FFE) { idx++; continue; }
    if (idx + 5 > totalVals) break;
    int bMinLat = (int16_t)pgm_read_word(&data[idx + 1]);
    int bMaxLat = (int16_t)pgm_read_word(&data[idx + 2]);
    int bMinLon = (int16_t)pgm_read_word(&data[idx + 3]);
    int bMaxLon = (int16_t)pgm_read_word(&data[idx + 4]);
    idx += 5;
    int start = idx;
    int end = start;
    while (end < totalVals && (int16_t)pgm_read_word(&data[end]) != 0x7FFF) end += 2;
    bool skip = (bMaxLat < cyCD - halfLat) || (bMinLat > cyCD + halfLat);
    if (!skip) {
      int bMid = (bMinLon + bMaxLon) / 2;
      int dl = bMid - cxCD;
      while (dl > 18000) dl -= 36000;
      while (dl < -18000) dl += 36000;
      int span = bMaxLon - bMinLon;
      if (dl + span / 2 < -halfLon || dl - span / 2 > halfLon) skip = true;
    }
    if (!skip) {
      int y1 = MAP_H / 2 - (int)(((long)(bMaxLat - cyCD) * MAP_H) / latR);
      int y2 = MAP_H / 2 - (int)(((long)(bMinLat - cyCD) * MAP_H) / latR);
      if (y1 < 0) y1 = 0;
      if (y2 >= MAP_H) y2 = MAP_H - 1;
      for (int sy = y1; sy <= y2; sy++) {
        int n = 0;
        float y = sy + 0.5f;
        int prevLat = (int16_t)pgm_read_word(&data[start]);
        int prevLon = (int16_t)pgm_read_word(&data[start + 1]);
        int px, py;
        atlasProjCD(prevLat, prevLon, cxCD, cyCD, lonR, latR, px, py);
        float pfx = px, pfy = py;
        for (int k = start + 2; k < end; k += 2) {
          int lat = (int16_t)pgm_read_word(&data[k]);
          int lon = (int16_t)pgm_read_word(&data[k + 1]);
          int cx2, cy2;
          atlasProjCD(lat, lon, cxCD, cyCD, lonR, latR, cx2, cy2);
          float cfx = cx2, cfy = cy2;
          if (abs(lon - prevLon) <= 18000) {
            if ((pfy <= y && cfy > y) || (cfy <= y && pfy > y)) {
              if (n < 96) xs[n++] = pfx + (cfx - pfx) * (y - pfy) / (cfy - pfy);
            }
          }
          pfx = cfx; pfy = cfy; prevLon = lon;
        }
        for (int a = 1; a < n; a++) {
          float t = xs[a];
          int b = a - 1;
          while (b >= 0 && xs[b] > t) { xs[b + 1] = xs[b]; b--; }
          xs[b + 1] = t;
        }
        for (int a = 0; a + 1 < n; a += 2) {
          int x0 = (int)lroundf(xs[a]), x1 = (int)lroundf(xs[a + 1]);
          if (x0 < 0) x0 = 0;
          if (x1 > SCR_W) x1 = SCR_W;
          if (x1 > x0) view.fillRect(x0, sy, x1 - x0, 1, color);
        }
      }
    }
    idx = end;
    if (idx < totalVals) idx++;  // skip 0x7FFF
  }
}

static void drawAtlasLines(const int16_t *data, int totalVals, uint16_t color, int cxCD, int cyCD, int lonR, int latR, bool dashed = false) {
  int idx = 0, prevX = 0, prevY = 0, prevLon = 0;
  int segNo = 0;
  bool active = false;
  const int halfLon = lonR / 2, halfLat = latR / 2;
  while (idx < totalVals) {
    int16_t v = (int16_t)pgm_read_word(&data[idx]);
    if (v == 0x7FFF) {
      idx++;
      if (idx >= totalVals) break;
      if ((int16_t)pgm_read_word(&data[idx]) == 0x7FFF) break;
      active = false;
      continue;
    }
    if (v == 0x7FFE) {
      if (idx + 5 > totalVals) break;
      int bMinLat = (int16_t)pgm_read_word(&data[idx + 1]);
      int bMaxLat = (int16_t)pgm_read_word(&data[idx + 2]);
      int bMinLon = (int16_t)pgm_read_word(&data[idx + 3]);
      int bMaxLon = (int16_t)pgm_read_word(&data[idx + 4]);
      idx += 5;
      bool skip = (bMaxLat < cyCD - halfLat) || (bMinLat > cyCD + halfLat);
      if (!skip) {
        int bMid = (bMinLon + bMaxLon) / 2;
        int dl = bMid - cxCD;
        while (dl > 18000) dl -= 36000;
        while (dl < -18000) dl += 36000;
        int span = bMaxLon - bMinLon;
        if (dl + span / 2 < -halfLon || dl - span / 2 > halfLon) skip = true;
      }
      if (skip) {
        while (idx < totalVals && (int16_t)pgm_read_word(&data[idx]) != 0x7FFF) idx++;
        if (idx < totalVals) idx++;
        active = false;
        continue;
      }
      active = false;
      continue;
    }
    if (idx + 1 >= totalVals) break;
    int16_t latS = v;
    int16_t lonS = (int16_t)pgm_read_word(&data[idx + 1]);
    idx += 2;
    int sx, sy;
    atlasProjCD(latS, lonS, cxCD, cyCD, lonR, latR, sx, sy);
    // A shape that crosses the +-180 degree edge must not draw a line all
    // the way across the screen. Skip that one joining segment.
    bool acrossMapEdge = active && abs((int)lonS - prevLon) > 18000;
    if (active && !acrossMapEdge) {
      bool in = (sx >= -8 && sx < SCR_W + 8 && sy >= -8 && sy < MAP_H + 8) ||
                (prevX >= -8 && prevX < SCR_W + 8 && prevY >= -8 && prevY < MAP_H + 8);
      if (in && !(dashed && (segNo % 3) == 2)) view.drawLine(prevX, prevY, sx, sy, color);
      segNo++;
    }
    prevX = sx; prevY = sy; prevLon = lonS;
    active = true;
  }
}

// Use the same brightness inversion as the street tiles for night mode.
static uint16_t atlasNightColor(uint16_t c) {
  int r = ((c >> 11) & 31) << 3, g = ((c >> 5) & 63) << 2, b = (c & 31) << 3;
  int L = (r * 77 + g * 150 + b * 29) >> 8;
  int Ld = 28 + (((255 - L) * 160) >> 8);
  int d = Ld - L;
  r += d; g += d; b += d;
  r = r < 0 ? 0 : (r > 255 ? 255 : r);
  g = g < 0 ? 0 : (g > 255 ? 255 : g);
  b = b < 0 ? 0 : (b > 255 ? 255 : b);
  return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static void drawAtlasView() {
  clampAtlasCenter();
  // Tile-matched palette: exact sea blue and land green as the street tiles,
  // with grey borders and purple labels. Night uses the same dark inversion.
  auto AC = [&](uint16_t c) -> uint16_t { return darkNow ? atlasNightColor(c) : c; };
  // Colours taken from the map tiles so the atlas blends into the street map:
  // sea RGB(126,214,234), land RGB(183,238,210), labels RGB(47,48,52), white halo.
  const uint16_t ATLAS_SEA = AC(0x7EBD);
  const uint16_t ATLAS_LAND = AC(0xB77A);
  const uint16_t ATLAS_BG = ATLAS_LAND;
  const uint16_t ATLAS_COAST = AC(0x6E1A);    // soft darker sea edge
  const uint16_t ATLAS_BORDER = AC(0x8C92);   // light grey border
  const uint16_t ATLAS_LAKE = ATLAS_SEA;
  const uint16_t ATLAS_CITY_HI = AC(0x2986);  // dark grey, like the tile labels
  const uint16_t ATLAS_CITY_MID = AC(0x5B2D);
  const uint16_t ATLAS_CITY_LO = AC(0x8C92);
  const uint16_t ATLAS_LABEL = AC(0x2986);    // dark grey text
  const uint16_t ATLAS_HALO = AC(0xF7BE);     // near-white halo
  view.fillSprite(ATLAS_SEA);
  const int32_t lonR = atlasLonRange(vLevel);
  const int32_t latR = atlasLatRange(vLevel);
  const int cxCD = (int)lround(vLon * 100.0);
  const int cyCD = (int)lround(atlasDisplayLat() * 100.0);
  drawAtlasFill(atlasLand, sizeof(atlasLand) / sizeof(atlasLand[0]), ATLAS_LAND, cxCD, cyCD, lonR, latR);
  drawAtlasFill(atlasLakes, sizeof(atlasLakes) / sizeof(atlasLakes[0]), ATLAS_LAKE, cxCD, cyCD, lonR, latR);

  // Back to front: filled land/lakes, dashed country borders, coastlines.
  drawAtlasLines(atlasBorders, sizeof(atlasBorders) / sizeof(atlasBorders[0]), ATLAS_BORDER, cxCD, cyCD, lonR, latR, true);
  drawAtlasLines(atlasCoast, sizeof(atlasCoast) / sizeof(atlasCoast[0]), ATLAS_COAST, cxCD, cyCD, lonR, latR);

  // Cities: square marks, names only when zoomed in.
  view.setFont(&fonts::Font0);
  for (int i = 0; i < ATLAS_CITY_COUNT; i++) {
    AtlasCity c;
    memcpy_P(&c, &atlasCities[i], sizeof(c));
    if (vLevel <= 1 && c.rank > 3) continue;
    int sx, sy;
    atlasProjCD(c.lat, c.lon, cxCD, cyCD, lonR, latR, sx, sy);
    if (sx < 1 || sx >= SCR_W - 1 || sy < 1 || sy >= MAP_H - 1) continue;
    if (c.rank <= 2) view.fillRect(sx - 1, sy - 1, 3, 3, ATLAS_CITY_HI);
    else if (c.rank <= 4) view.fillRect(sx, sy, 2, 2, ATLAS_CITY_MID);
    else view.fillRect(sx, sy, 2, 2, ATLAS_CITY_LO);
    bool label = (vLevel >= 3 && c.rank <= 5) || (vLevel == 2 && c.rank <= 2);
    if (label) {
      int tw = (int)strlen(c.name) * 6;
      int tx = sx + 4;
      if (tx + tw > SCR_W) tx = sx - 4 - tw;
      if (tx < 0) tx = 0;
      int ty = sy - 4;
      if (ty < 0) ty = 0;
      if (ty > MAP_H - 9) ty = MAP_H - 9;
      view.fillRect(tx - 1, ty - 1, tw + 2, 9, ATLAS_HALO);
      view.setTextColor(ATLAS_LABEL);
      view.setCursor(tx, ty);
      view.print(c.name);
    }
  }

  // Active route on the atlas.
  if (activeRoute.size() >= 2) {
    int px = 0, py = 0;
    bool hp = false;
    double plon = 0;
    uint16_t rc = activeRouteIsStreet ? (darkNow ? 0x07E0 : 0x05E0) : (darkNow ? 0x07FF : 0x041F);
    for (size_t i = 0; i < activeRoute.size(); i++) {
      float sx, sy;
      bool ok = atlasXY(activeRoute[i].lat, activeRoute[i].lon, sx, sy);
      bool wrap = fabs((double)activeRoute[i].lon - plon) > 180.0;
      if (ok && hp && !wrap) view.drawLine(px, py, (int)sx, (int)sy, rc);
      px = (int)sx; py = (int)sy; hp = ok; plon = activeRoute[i].lon;
    }
  }

  // Breadcrumb trail (skip the jump across the 180 degree line).
  if (trailOn) {
    float px = 0, py = 0;
    bool hp = false;
    double plon = 0;
    for (int i = 0; i < trailCnt; i++) {
      const TrailPt &p = trail[(trailHead - trailCnt + i + TRAIL_N) % TRAIL_N];
      float sx, sy;
      bool ok = atlasXY(p.lat, p.lon, sx, sy);
      bool wrap = fabs(p.lon - plon) > 180.0;
      if (ok && hp && !wrap) view.drawLine((int)px, (int)py, (int)sx, (int)sy, C_TRAIL);
      px = sx; py = sy; hp = ok; plon = p.lon;
    }
  }

  float sx, sy;
  if (homeValid && atlasXY(homeLat, homeLon, sx, sy)) view.fillRect((int)sx - 2, (int)sy - 2, 5, 5, C_HOME);
  if (pinValid && atlasXY(pinLat, pinLon, sx, sy)) view.fillCircle((int)sx, (int)sy, 2, 0x5D1F);
  double ol, on;
  if (havePos(ol, on) && atlasXY(ol, on, sx, sy)) {
    // Same rule as the street map: red dot with a live fix, grey dot without.
    uint16_t mc = motion.live() ? C_ME : C_DIM;
    view.fillCircle((int)sx, (int)sy, 2, mc);
    view.drawCircle((int)sx, (int)sy, 4, 0xFFFF);
  }
}


static void drawInfoView() {
  view.fillSprite(H_BG);
  drawHeader("Info");
  char s[72];
  int y = 19;
  auto line = [&](const char *t, uint16_t c = H_TEXT) {
    view.setTextColor(c);
    view.setCursor(6, y);
    view.print(t);
    y += 11;
  };
  const GnssFix &f = gnss.fix;
  if (f.valid) {
    sprintf(s, "Lat %.5f%s  Lon %.5f%s", fabs(f.lat), f.lat >= 0 ? "N" : "S", fabs(f.lon), f.lon >= 0 ? "E" : "W");
    line(s);
    float spd = motion.live() ? motion.speedKmh() : f.speedKmh;
    float hdg = motion.haveHeading() ? motion.headingDeg() : f.course;
    if (ukUnits) sprintf(s, "Alt %.1fm  HDOP %.1f  %.0fmph %.0f", f.alt, f.hdop, spd * 0.621371f, hdg);
    else sprintf(s, "Alt %.1fm  HDOP %.1f  %.0fkm/h %.0f", f.alt, f.hdop, spd, hdg);
    line(s);
  } else {
    line("No fix yet (needs open sky)", H_WARN);
    line("On a plane: hold it by the window", H_DIM);
  }
  int yy, mo, d, h, mi, sc;
  if (gnss.utcNow(yy, mo, d, h, mi, sc)) {
    sprintf(s, "%04d-%02d-%02d UTC %02d:%02d:%02d", yy, mo, d, h, mi, sc);
    line(s);
    int bj = (h + 8) % 24;
    int off = usDst(yy, mo, d, h) ? 4 : 5;
    int us = (h - off + 24) % 24;
    char lt[16] = "";
    localTimeStr(lt, true);
    sprintf(s, "Local %s  BJ %02d:%02d  ET %02d:%02d", lt, bj, mi, us, mi);
    line(s);
  } else {
    line("Time: waiting for GPS", H_DIM);
    line("");
  }
  sprintf(s, "Used %d / view %d / signal %d", f.satsUsed, gnss.visibleCount(), gnss.trackedCount());
  line(s);
  bool alive = gnss.lastByteMs && millis() - gnss.lastByteMs < 3000;
  sprintf(s, "GPS %s %lu RX%d msg%lu", alive ? "OK" : "no data", (unsigned long)gnss.baud, gnss.rxPin,
          (unsigned long)gnss.sentences);
  line(s, alive ? H_OK : C_BAD);
  sprintf(s, "SD %s %dM pak%d rd%lu de%lu heap%luK", sdOk ? "OK" : "none", (int)(sdFreq / 1000000), mapRenderer.packCount(),
          (unsigned long)mapRenderer.readErrors, (unsigned long)mapRenderer.decodeErrors, (unsigned long)(ESP.getFreeHeap() / 1024));
  line(s, (sdOk && tilesOk) ? H_OK : C_BAD);
  if (voiceHaveClips()) snprintf(s, sizeof(s), "Voice %d clips %s", voiceClipCount(), voiceDirName());
  else snprintf(s, sizeof(s), "Voice 0 clips /map/voice");
  line(s, voiceHaveClips() ? H_OK : H_WARN);
}


// Fold accented letters and symbols to plain ASCII for the small display
// font. "Caffè" -> "Caffe", curly quotes -> straight quotes.
static void foldAscii(const char *s, char *out, int n) {
  int j = 0;
  if (!s) s = "";
  for (size_t i = 0; s[i] && j < n - 1;) {
    unsigned char c = (unsigned char)s[i];
    if (c < 0x80) {
      if (c == '\r' || c == '\n' || c == '\t') { i++; continue; }
      out[j++] = (char)c; i++; continue;
    }
    uint32_t cp = 0;
    int extra = 1;
    if ((c & 0xE0) == 0xC0) cp = c & 0x1Fu;
    else if ((c & 0xF0) == 0xE0) { cp = c & 0x0Fu; extra = 2; }
    else if ((c & 0xF8) == 0xF0) { cp = c & 0x07u; extra = 3; }
    else { i++; continue; }
    i++;
    for (int k = 0; k < extra && s[i]; k++, i++) cp = (cp << 6) | ((unsigned char)s[i] & 0x3F);
    if (cp == 0x2018 || cp == 0x2019) out[j++] = '\'';
    else if (cp == 0x201C || cp == 0x201D) out[j++] = '"';
    else if (cp == 0x2013 || cp == 0x2014) out[j++] = '-';
    else if (cp == 0x00A0) out[j++] = ' ';
    else if (cp == 0x00B7) out[j++] = '-';
    else if (cp >= 0xC0 && cp <= 0xFF) {
      if (cp == 0xD7) out[j++] = 'x';
      else if (cp == 0xF7) out[j++] = '/';
      else if (cp == 0xC6) out[j++] = 'A';
      else if (cp == 0xE6) out[j++] = 'a';
      else if (cp == 0xDE) out[j++] = 'T';
      else if (cp == 0xFE) out[j++] = 't';
      else if (cp == 0xDF) out[j++] = 's';
      else {
        uint32_t u = cp & ~0x20u;
        char b = 0;
        if (u <= 0xC5) b = 'A';
        else if (u == 0xC7) b = 'C';
        else if (u <= 0xCB) b = 'E';
        else if (u <= 0xCF) b = 'I';
        else if (u == 0xD0) b = 'D';
        else if (u == 0xD1) b = 'N';
        else if (u <= 0xD6) b = 'O';
        else if (u == 0xD8) b = 'O';
        else if (u <= 0xDC) b = 'U';
        else if (u == 0xDD) b = 'Y';
        if (b) out[j++] = (char)((cp >= 0xE0) ? (b | 0x20) : b);
      }
    }
  }
  out[j] = 0;
  while (j > 0 && out[j - 1] == ' ') out[--j] = 0;
}

static const char *nameOf(const PlaceRec &p) {
  static char b[96];
  foldAscii(p.en[0] ? p.en : p.zh, b, sizeof(b));
  if (!b[0]) {
    // No English name: use the category label instead of odd glyphs.
    const char *d = strrchr(p.det, '|');
    d = d ? d + 1 : p.det;
    foldAscii(d, b, sizeof(b));
    char *sep = strstr(b, " - ");
    if (sep) *sep = 0;
    if (!b[0]) strcpy(b, "Place");
  }
  return b;
}

// Category line shown at the bottom of the results list, e.g.
// "Place of worship - London". Uses only the English part of the detail.
static const char *detailOf(const PlaceRec &p) {
  static char b[128];
  const char *d = strrchr(p.det, '|');
  d = d ? d + 1 : p.det;
  foldAscii(d, b, sizeof(b));
  return b;
}

static void runSearch() {
  double la = 0, lo = 0;
  bool hp = havePos(la, lo);
  if (!hp && page == PAGE_SEARCH) { la = vLat; lo = vLon; hp = true; }
  sCount = placeSearch.search(sQuery, hp, la, lo, sRes, 20);

  if (homeValid) {
    char q[32]; int j = 0;
    for (int i = 0; sQuery[i] && j < 31; i++) if (sQuery[i] != ' ') q[j++] = tolower((unsigned char)sQuery[i]);
    q[j] = 0;
    if (j >= 2 && (!strncmp("home", q, j) || !strncmp("jia", q, j))) {
      if (sCount == 20) sCount--;
      memmove(&sRes[1], &sRes[0], sizeof(PlaceRec) * sCount);
      PlaceRec &h = sRes[0];
      memset(&h, 0, sizeof(h));
      h.lat = homeLat; h.lon = homeLon; h.zoom = 16;
      h.zh[0] = 0; strcpy(h.en, "Home"); strcpy(h.det, "My home");
      h.distKm = hp ? (float)gcKm(la, lo, homeLat, homeLon) : -1;
      sCount++;
    }
  }
  sSel = 0; sTop = 0;
  sPending = false;
  sSearched = true;
}

static void drawSearchView() {
  view.fillSprite(H_BG);
  // Title line: what we search for and how many results.
  view.setFont(&fonts::FreeSansBold9pt7b);
  view.setTextColor(H_TEXT);
  view.setCursor(10, 1);
  char hin[52], head[52];
  if (sNearby && !sQuery[0]) snprintf(hin, sizeof(hin), "Near you");
  else if (sQuery[0]) snprintf(hin, sizeof(hin), "%s%s", searchRoute ? "Go: " : "Find: ", sQuery);
  else snprintf(hin, sizeof(hin), searchRoute ? "Where to?" : "Find a place");
  bool blink = !sNearby && sQuery[0] && !sPending && ((millis() / 500) & 1);
  if (blink) strcat(hin, "_");
  fitText(view, hin, SCR_W - 54, head, sizeof(head));
  view.print(head);
  view.setFont(&fonts::Font0);
  if (sSearched && (sQuery[0] || sNearby)) {
    char c[12];
    sprintf(c, "%d", sCount);
    view.setTextColor(sCount ? H_MINT : H_WARN);
    view.setCursor(SCR_W - view.textWidth(c) - 10, 5);
    view.print(c);
  }
  view.fillRect(10, 17, SCR_W - 20, 1, H_LINE);
  if (!placesOk) {
    view.setTextColor(H_WARN);
    view.setCursor(8, 24); view.print("No place database on SD");
    view.setTextColor(H_DIM);
    view.setCursor(8, 40); view.print("Build it: tools/build_places.py");
    view.setCursor(8, 54); view.print("Put places.dat/.idx in /map/");
    return;
  }
  if (!sQuery[0] && !sNearby) {
    view.setTextColor(H_TEXT);
    view.setCursor(8, 24); view.print("Type a place or airport code");
    view.setTextColor(H_DIM);
    view.setCursor(8, 38); view.print("e.g. Starbucks, Museum, JFK");
    view.setCursor(8, 52); view.print("; . move   Enter go");
    view.setCursor(8, 66); view.print("Del back   = coordinates");
    char db[40];
    snprintf(db, sizeof(db), "Places in DB: %lu", (unsigned long)placeSearch.count());
    view.setCursor(8, 92); view.print(db);
    return;
  }
  if (sPending) {
    view.setTextColor(H_DIM);
    view.setCursor(8, 26); view.print("Searching...");
    return;
  }
  if (!sCount) {
    bool geo = SD.exists("/map/places.geo");
    view.setTextColor(H_WARN);
    view.setCursor(8, 26); view.print(sNearby ? (geo ? "No places nearby" : "No places.geo file") : "Nothing found");
    view.setTextColor(H_DIM);
    view.setCursor(8, 42); view.print(sNearby ? (geo ? "Try a wider map view" : "Copy places.geo to SD /map/") : "Try fewer letters");
    return;
  }
  const int ROWS = 5, RH = 15, Y0 = 19;
  if (sSel < sTop) sTop = sSel;
  if (sSel >= sTop + ROWS) sTop = sSel - ROWS + 1;
  double la, lo;
  bool hp = havePos(la, lo);
  int shown = sCount < ROWS ? sCount : ROWS;
  view.fillSmoothRoundRect(6, Y0 - 1, SCR_W - 12, shown * RH + 2, 10, H_PANEL);
  for (int r = 0; r < shown; r++) {
    const PlaceRec &p = sRes[sTop + r];
    int y = Y0 + r * RH;
    bool sel = (sTop + r) == sSel;
    if (sel) {
      view.fillSmoothRoundRect(9, y, SCR_W - 18, RH - 1, 6, H_PANEL2);
      view.fillSmoothRoundRect(11, y + 3, 3, RH - 7, 1, H_ACCENT);
    } else if (r < shown - 1) view.fillRect(16, y + RH - 1, SCR_W - 32, 1, H_LINE);
    char d[24] = "", line[96];
    fmtDist(p.distKm, d);
    // Near me: the name gets the full row; distance and type go below.
    if (sNearby) d[0] = 0;
    else if (d[0] && hp) { strcat(d, " "); strcat(d, dirName(la, lo, p.lat, p.lon)); }
    int dw = view.textWidth(d);
    fitText(view, nameOf(p), SCR_W - dw - 28, line, sizeof(line));
    view.setTextColor(H_TEXT);
    view.setCursor(16, y + 3);
    view.print(line);
    view.setTextColor(sel ? H_ACCENT : H_SUBTLE);
    view.setCursor(SCR_W - 14 - dw, y + 3);
    view.print(d);
  }
  if (sCount > ROWS) {
    int h = (MAP_H - Y0) * ROWS / sCount;
    int y = Y0 + (MAP_H - Y0 - h) * sTop / (sCount - ROWS);
    view.fillRect(SCR_W - 5, y, 2, h, H_DIM);
  }
  // Bottom line: what the selected place is (category; for Near me also
  // the distance and direction).
  {
    const PlaceRec &sp = sRes[sSel];
    const char *det = detailOf(sp);
    char dt[160], dl[160], dd[24];
    if (sNearby && hp && sp.distKm >= 0) {
      fmtDist(sp.distKm, dd);
      snprintf(dt, sizeof(dt), "%s  -  %s %s", det[0] ? det : "Place", dd, dirName(la, lo, sp.lat, sp.lon));
    } else snprintf(dt, sizeof(dt), "%s", det[0] ? det : "Place");
    view.fillSmoothRoundRect(6, 95, SCR_W - 12, 13, 6, H_PANEL);
    fitText(view, dt, SCR_W - 24, dl, sizeof(dl));
    view.setTextColor(H_SUBTLE);
    view.setCursor(12, 98);
    view.print(dl);
  }
}

static void gotoResult(const PlaceRec &p) {
  vLat = p.lat; vLon = p.lon;
  int lv = p.zoom + 2;
  if (lv < GLOBE_LEVELS) lv = GLOBE_LEVELS;
  if (lv > MAX_LEVEL) lv = MAX_LEVEL;
  vLevel = lv;
  follow = false;
  page = 0;
  pinValid = true; pinLat = p.lat; pinLon = p.lon;
  strncpy(pinName, nameOf(p), sizeof(pinName) - 1);
  dirty = true;
}

struct QuickDest { double lat, lon; char name[32]; };
static QuickDest quickBuf[40];  // shared list buffer (keeps 2 KB off the stack)
static int buildQuickDests(QuickDest *out, int max) {
  int n = 0;
  auto add = [&](double la, double lo, const char *nm) {
    if (n >= max) return;
    for (int i = 0; i < n; i++) {
      if (strcmp(out[i].name, nm) == 0 && gcKm(out[i].lat, out[i].lon, la, lo) < 0.2) return;
    }
    out[n].lat = la; out[n].lon = lo;
    strncpy(out[n].name, nm, 31); out[n].name[31] = 0;
    n++;
  };
  if (homeValid) add(homeLat, homeLon, "Home");
  if (workValid) add(workLat, workLon, "Work");
  for (const auto &w : recents) {
    if (homeValid && strcmp(w.name, "Home") == 0) continue;
    if (workValid && strcmp(w.name, "Work") == 0) continue;
    add(w.lat, w.lon, w.name);
  }
  for (const auto &w : savedLocs) add(w.lat, w.lon, w.name);
  return n;
}

// "Where to?" menu: Search, Coordinates, then Home / Work / Recents / Saved.
struct WhereItem { char label[32]; char tag[20]; double lat, lon; uint8_t kind; int8_t src; uint8_t idx; };
struct WhereBuf { int count; WhereItem item[40]; };
static WhereBuf whereBuf;
static int whereSel = 0, whereTop = 0;
static int buildWhereList() {
  WhereBuf &wb = whereBuf;
  wb.count = 0;
  auto add = [&](const char *label, const char *tag, double la, double lo, uint8_t kind, int8_t src, uint8_t idx) {
    if (wb.count >= 40) return;
    WhereItem &it = wb.item[wb.count++];
    snprintf(it.label, sizeof(it.label), "%s", label);
    snprintf(it.tag, sizeof(it.tag), "%s", tag);
    it.lat = la; it.lon = lo; it.kind = kind; it.src = src; it.idx = idx;
  };
  add("Search places", "S", 0, 0, 0, 0, 0);
  add("Coordinates", "N", 0, 0, 1, 0, 0);
  double la = 0, lo = 0;
  bool hp = havePos(la, lo);
  auto addDest = [&](double dla, double dlo, const char *nm, const char *kindName, int8_t src, uint8_t idx) {
    // Do not show the same place twice (for example Home saved in Recents).
    for (int i = 2; i < wb.count; i++) {
      if (strcmp(wb.item[i].label, nm) == 0 && gcKm(wb.item[i].lat, wb.item[i].lon, dla, dlo) < 0.2) return;
    }
    char tag[20];
    if (hp) {
      char d[12]; fmtDist((float)gcKm(la, lo, dla, dlo), d);
      if (kindName) snprintf(tag, sizeof(tag), "%s %s", kindName, d);
      else snprintf(tag, sizeof(tag), "%s", d);
    } else snprintf(tag, sizeof(tag), "%s", kindName ? kindName : "");
    add(nm, tag, dla, dlo, 2, src, idx);
  };
  if (homeValid) addDest(homeLat, homeLon, "Home", nullptr, 0, 0);
  if (workValid) addDest(workLat, workLon, "Work", nullptr, 0, 0);
  int ri = 0;
  for (const auto &w : recents) {
    uint8_t idx = (uint8_t)ri++;
    if (homeValid && strcmp(w.name, "Home") == 0) continue;
    if (workValid && strcmp(w.name, "Work") == 0) continue;
    addDest(w.lat, w.lon, w.name, "Recent", 1, idx);
  }
  int si = 0;
  for (const auto &w : savedLocs) addDest(w.lat, w.lon, w.name, "Saved", 2, (uint8_t)si++);
  return wb.count;
}

static void drawCoordView() {
  view.fillSprite(H_BG);
  view.setFont(&fonts::Font0);
  if (coordMode == 1) {
    drawHeader("Coordinates");
    view.setTextColor(H_DIM);
    view.setCursor(8, 22);
    view.print(coordForRoute ? "Route to these coordinates" : "Enter coordinates");
    view.fillSmoothRoundRect(6, 34, SCR_W - 12, 20, 6, coordField == 0 ? H_PANEL2 : H_PANEL);
    if (coordField == 0) view.drawRoundRect(6, 34, SCR_W - 12, 20, 6, H_ACCENT);
    view.setTextColor(H_CYAN); view.setCursor(12, 40); view.print("Lat ");
    view.setTextColor(H_TEXT); view.print(coordLatStr);
    if (coordField == 0 && ((millis() / 500) & 1)) view.print("_");
    view.fillSmoothRoundRect(6, 58, SCR_W - 12, 20, 6, coordField == 1 ? H_PANEL2 : H_PANEL);
    if (coordField == 1) view.drawRoundRect(6, 58, SCR_W - 12, 20, 6, H_ACCENT);
    view.setTextColor(H_CYAN); view.setCursor(12, 64); view.print("Lon ");
    view.setTextColor(H_TEXT); view.print(coordLonStr);
    if (coordField == 1 && ((millis() / 500) & 1)) view.print("_");
    view.setTextColor(H_DIM); view.setCursor(8, 85); view.print("Type digits, '-' or '.'");
    view.setCursor(8, 97); view.print(coordField == 0 ? "Enter: next (Lon)   Del: back" : "Enter: route here   Del: back");
    return;
  }
  if (coordMode == 2) {
    drawHeader("Saved places");
    if (savedLocs.empty()) {
      view.setTextColor(H_DIM); view.setCursor(8, 30); view.print("No saved places yet.");
      view.setCursor(8, 46); view.print("Save a place from the map menu."); return;
    }
    int top = savedSel >= 4 ? savedSel - 3 : 0;
    for (int r = 0; r < 4 && top + r < (int)savedLocs.size(); r++) {
      int idx = top + r, y = 20 + r * 15;
      bool sel = idx == savedSel;
      view.fillSmoothRoundRect(4, y - 1, SCR_W - 8, 14, 6, sel ? H_PANEL2 : H_PANEL);
      if (sel) view.fillSmoothRoundRect(7, y + 2, 3, 8, 1, H_ACCENT);
      char line[52];
      snprintf(line, sizeof(line), "%s", savedLocs[idx].name);
      view.setTextColor(H_TEXT); view.setCursor(12, y + 2); view.print(line);
    }
    view.setCursor(8, 85); view.setTextColor(H_DIM);
    if (savedRenaming) {
      view.print("Rename: "); view.print(savedRenameBuf); view.print("_");
      view.setCursor(8, 97); view.print("Enter: save   Del: back");
    } else {
      view.print("; . select   R: rename   Del: delete");
      view.setCursor(8, 97); view.print("Enter: route here");
    }
    return;
  }
  // Where to?
  drawHeader("Where to?");
  int n = buildWhereList();
  if (whereSel >= n) whereSel = n - 1;
  if (whereSel < 0) whereSel = 0;
  const int ROWS = 6, RH = 14, Y0 = 20;
  if (whereSel < whereTop) whereTop = whereSel;
  if (whereSel >= whereTop + ROWS) whereTop = whereSel - ROWS + 1;
  if (whereTop > n - ROWS) whereTop = n - ROWS > 0 ? n - ROWS : 0;
  int shown = n < ROWS ? n : ROWS;
  view.fillSmoothRoundRect(6, Y0 - 1, SCR_W - 12, shown * RH + 2, 10, H_PANEL);
  for (int r = 0; r < shown; r++) {
    int idx = whereTop + r;
    int y = Y0 + r * RH;
    bool sel = idx == whereSel;
    if (sel) {
      view.fillSmoothRoundRect(9, y, SCR_W - 18, RH - 1, 6, H_PANEL2);
      view.fillSmoothRoundRect(11, y + 3, 3, RH - 7, 1, H_ACCENT);
    } else if (r < shown - 1) view.fillRect(16, y + RH - 1, SCR_W - 32, 1, H_LINE);
    const WhereItem &it = whereBuf.item[idx];
    char lab[32];
    int tw = view.textWidth(it.tag);
    fitText(view, it.label, SCR_W - 26 - tw - 8, lab, sizeof(lab));
    view.setTextColor(H_TEXT);
    view.setCursor(16, y + 3);
    view.print(lab);
    view.setTextColor(sel ? H_ACCENT : H_SUBTLE);
    view.setCursor(SCR_W - 14 - tw, y + 3);
    view.print(it.tag);
  }
  if (n > ROWS) {
    int h = (MAP_H - Y0) * ROWS / n;
    int y = Y0 + (MAP_H - Y0 - h) * whereTop / (n - ROWS);
    view.fillRect(SCR_W - 5, y, 2, h, H_DIM);
  }
}
static void drawHelpView() {
  view.fillSprite(H_BG);
  drawHeader("Help");
  view.setFont(&fonts::Font0);
  static const char *keys[] = {"=  -", "; . , /", "F", "Enter", "Space", "R", "V  E  U", "1 2 3", "4 5 6", "G  J  K"};
  static const char *what[] = {"zoom in / out", "pan the map", "where I am", "place menu / go", "route to map centre",
                               "guide on / off", "voice / mode / units", "Explore / Near me / Go to",
                               "Saved / Settings / Info", "home route / set home, work"};
  int y = 20;
  for (int i = 0; i < 10; i++) {
    view.setTextColor(H_SUBTLE);
    view.setCursor(10, y);
    view.print(keys[i]);
    view.setTextColor(H_TEXT);
    view.setCursor(78, y);
    view.print(what[i]);
    y += 9;
  }
}

static void drawSettingsView() {
  view.fillSprite(H_BG);
  drawHeader("Settings");
  view.fillSmoothRoundRect(8, 20, SCR_W - 16, 88, 10, H_PANEL);
  static const uint16_t modeTone[] = {H_MINT, H_CYAN, H_ORANGE};
  int y = 22, rowI = 0;
  auto row = [&](const char *key, const char *name, const char *val, uint16_t c = H_TEXT) {
    if (rowI > 0) view.fillRect(16, y - 2, SCR_W - 32, 1, H_LINE);
    view.setTextColor(H_SUBTLE); view.setCursor(16, y); view.print(name);
    view.setTextColor(c); view.setCursor(104, y); view.print(val);
    int kw = view.textWidth(key);
    view.fillSmoothRoundRect(SCR_W - 34, y - 2, 20, 11, 4, H_PANEL2);
    view.setTextColor(H_ACCENT);
    view.setCursor(SCR_W - 34 + (20 - kw) / 2, y);
    view.print(key);
    y += 11;
    rowI++;
  };
  row("D", "Sleep", SLEEP_NAMES[sleepIdx], sleepIdx == 4 ? H_MINT : H_WARN);
  row("B", "Bright", BRIGHT_NAMES[brightIdx]);
  row("N", "Night", NIGHT_NAMES[nightMode], H_CYAN);
  row("V", "Voice", voiceOn ? "On" : "Off", voiceOn ? H_MINT : H_DIM);
  row("M", "Volume", VOL_NAMES[volIdx]);
  row("E", "Mode", ETA_NAMES[etaMode], modeTone[etaMode % 3]);
  row("U", "Units", ukUnits ? "UK" : "Metric");
  row("T", "Trail", trailOn ? "On" : "Off", trailOn ? H_MINT : H_DIM);
}



enum { NAV_NONE = 0, NAV_STRAIGHT, NAV_SLIGHT_L, NAV_SLIGHT_R, NAV_LEFT, NAV_RIGHT, NAV_SHARP_L, NAV_SHARP_R, NAV_UTURN, NAV_ARRIVE };
// Extra context for walk prompts (path entry, path exit, path fork, road crossing).
enum { CTX_NONE = 0, CTX_ENTER_PATH, CTX_TO_ROAD, CTX_FORK, CTX_CROSS };
struct NavResult { int kind; double turnM, remainM, totalM; int turnId; int nextKind; double nextM; int nextId; bool junction; int etaMin; bool enterPath; uint8_t ctx; };
// How close to a junction before saying NOW. Walking needs less distance than driving.
static double turnNowM() { return etaMode == 0 ? 12.0 : (etaMode == 1 ? 14.0 : 22.0); }

static double navBearing(double lat1, double lon1, double lat2, double lon2) {
  double cosL = cos(geo::d2r((lat1 + lat2) * 0.5));
  double dx = (lon2 - lon1) * cosL, dy = lat2 - lat1;
  if (dx == 0 && dy == 0) return 0;
  return atan2(dx, dy) * 180.0 / geo::PI_D;
}

// Shortest distance from a point to the active route line (metres).
// Check a window near the current route position first; scan the whole
// route only when the point is well off it. Keeps this cheap on long routes.
static double distToRouteM(double lat, double lon) {
  int n = (int)activeRoute.size();
  if (n < 2) return 1e18;
  int from = navProgSeg - 3;
  if (from < 0) from = 0;
  if (from > n - 2) from = n - 2;
  int winEnd = from + 60;
  if (winEnd > n - 1) winEnd = n - 1;
  double best = 1e18;
  for (int i = from; i < winEnd; i++) {
    double plat, plon, pd;
    closestPtOnSeg(lat, lon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
    if (pd < best) best = pd;
  }
  if (best <= 60.0) return best;
  best = 1e18;
  for (int i = 0; i + 1 < n; i++) {
    double plat, plon, pd;
    closestPtOnSeg(lat, lon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
    if (pd < best) best = pd;
  }
  return best;
}

static NavResult computeNav(double curLat, double curLon, bool haveCur) {
  NavResult res = {NAV_NONE, 0, 0, 0, -1, NAV_NONE, 0, -1, false, 1, false, CTX_NONE};
  const int n = (int)activeRoute.size();
  if (n < 2) return res;

  int bestI = 0;
  double bestD = 1e18, pLat = activeRoute[0].lat, pLon = activeRoute[0].lon;
  if (haveCur) {
    // Search from the last matched segment forward, plus a small window
    // behind. A loop starts and ends at the same place; without this the
    // final segment wins the tie and the guide says "Dest right" at once.
    int from = navProgSeg - 3;
    if (from < 0) from = 0;
    if (from > n - 2) from = n - 2;
    bestI = from;
    int winEnd = from + 60;
    if (winEnd > n - 1) winEnd = n - 1;
    for (int i = from; i < winEnd; i++) {
      double plat, plon, pd;
      closestPtOnSeg(curLat, curLon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
      if (pd < bestD - 0.05 || (pd <= bestD + 0.05 && i < bestI)) { bestD = pd; bestI = i; pLat = plat; pLon = plon; }
    }
    // If the point is not near the current part of the route (big jump or
    // reroute), search the whole remaining route once.
    if (bestD > 50.0) {
      bestD = 1e18; bestI = from;
      for (int i = from; i + 1 < n; i++) {
        double plat, plon, pd;
        closestPtOnSeg(curLat, curLon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
        if (pd < bestD - 0.05 || (pd <= bestD + 0.05 && i < bestI)) { bestD = pd; bestI = i; pLat = plat; pLon = plon; }
      }
    }
    if (bestI > navProgSeg) navProgSeg = bestI;
  }
  double sCur = 0, total = 0;
  for (int i = 0; i + 1 < n; i++) {
    double d = geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
    if (i < bestI) sCur += d;
    else if (i == bestI) sCur += geo::distM(activeRoute[i].lat, activeRoute[i].lon, pLat, pLon);
    total += d;
  }
  res.totalM = total;
  res.remainM = total - sCur;
  res.etaMin = routeEtaMinutes(bestI, pLat, pLon);
  if (res.remainM < 12.0) { res.kind = NAV_ARRIVE; res.turnM = res.remainM; return res; }
  // 2. Find the next real junction on the route, and the one after it
  // (for "turn left, then turn right" prompts). Only junction nodes can be
  // turns: shape points along the same street (bends) must not give an
  // instruction. Junctions split over 2-3 nodes a few metres apart are
  // treated as one junction, so one corner gives one instruction.
  auto turnAt = [&](int j, int j2) -> int {
    // Walking on a footpath: take shallow path forks as Keep left/right,
    // and keep the wider fork angle. Streets keep the old limits.
    uint8_t inCls = activeRoute[j].cls;
    uint8_t outCls = (j2 + 1 < n) ? activeRoute[j2 + 1].cls : 0;
    bool pathFork = etaMode == 0 && (inCls == 5 || outCls == 5);
    // 15 m before the junction and 15 m after it (to ignore short bits).
    double rem = 15.0, aLat = activeRoute[j].lat, aLon = activeRoute[j].lon;
    for (int k = j; k > 0 && rem > 0; k--) {
      double d = geo::distM(activeRoute[k - 1].lat, activeRoute[k - 1].lon, activeRoute[k].lat, activeRoute[k].lon);
      if (d >= rem) {
        double t = d > 0.001 ? rem / d : 0;
        aLat = activeRoute[k].lat + t * (activeRoute[k - 1].lat - activeRoute[k].lat);
        aLon = activeRoute[k].lon + t * (activeRoute[k - 1].lon - activeRoute[k].lon);
        rem = 0;
      } else { aLat = activeRoute[k - 1].lat; aLon = activeRoute[k - 1].lon; rem -= d; }
    }
    double bLat = activeRoute[j2].lat, bLon = activeRoute[j2].lon;
    rem = 15.0;
    for (int k = j2; k + 1 < n && rem > 0; k++) {
      double d = geo::distM(activeRoute[k].lat, activeRoute[k].lon, activeRoute[k + 1].lat, activeRoute[k + 1].lon);
      if (d >= rem) {
        double t = d > 0.001 ? rem / d : 0;
        bLat = activeRoute[k].lat + t * (activeRoute[k + 1].lat - activeRoute[k].lat);
        bLon = activeRoute[k].lon + t * (activeRoute[k + 1].lon - activeRoute[k].lon);
        rem = 0;
      } else { bLat = activeRoute[k + 1].lat; bLon = activeRoute[k + 1].lon; rem -= d; }
    }
    double b1 = navBearing(aLat, aLon, activeRoute[j].lat, activeRoute[j].lon);
    double b2 = navBearing(activeRoute[j2].lat, activeRoute[j2].lon, bLat, bLon);
    double delta = b2 - b1;
    while (delta > 180) delta -= 360;
    while (delta < -180) delta += 360;
    double a = fabs(delta);
    // Away from a junction, only a road-type change is a maneuver, and only
    // when the bearing changes by more than 35 degrees. This stops prompts on
    // degree-2 curves along a continuous footpath.
    if (activeRoute[j].xing == 0) {
      if (inCls == outCls) return NAV_NONE;
      if (a <= 35.0) return NAV_NONE;
    }
    // Walk: catch shallower Y-forks as Keep left/right (16-60 deg, 12-72 on a path).
    // Cycle/Drive keep the old 28 deg threshold to avoid noisy prompts.
    double minTurn = etaMode == 0 ? (pathFork ? 12.0 : 16.0) : 28.0;
    double slightMax = pathFork ? 72.0 : 60.0;
    if (a < minTurn) return NAV_NONE;
    if (a < slightMax) return delta > 0 ? NAV_SLIGHT_R : NAV_SLIGHT_L;
    if (a < 130.0) return delta > 0 ? NAV_RIGHT : NAV_LEFT;
    if (a < 165.0) return delta > 0 ? NAV_SHARP_R : NAV_SHARP_L;
    return NAV_UTURN;
  };
  // A short dogleg before a junction is easy to miss: the route bends left
  // and then turns right 10-30 m later. Without this, the right-turn prompt
  // arrives too early and the user turns into the wrong road. Find an
  // opposite-direction bend just before the junction and report both moves.
  auto turnDir = [](int k) -> int {
    return (k == NAV_SLIGHT_R || k == NAV_RIGHT || k == NAV_SHARP_R) ? 1 : -1;
  };
  auto leadBend = [&](int j, int jKind, int &kOut, int &kindOut, double &toJ) -> bool {
    double minTurn = etaMode == 0 ? 16.0 : 28.0;
    double back = 0.0;
    int lo = j;
    while (lo > 0) {
      double d = geo::distM(activeRoute[lo - 1].lat, activeRoute[lo - 1].lon, activeRoute[lo].lat, activeRoute[lo].lon);
      if (back + d > 34.0) break;
      back += d; lo--;
    }
    double dToJ = back;
    for (int k = lo; k < j; k++) {
      if (k > lo) dToJ -= geo::distM(activeRoute[k - 1].lat, activeRoute[k - 1].lon, activeRoute[k].lat, activeRoute[k].lon);
      if (dToJ < 6.0) break;
      if (activeRoute[k].xing) continue;
      double rem = 8.0, aLat = activeRoute[k].lat, aLon = activeRoute[k].lon;
      for (int q = k; q > 0 && rem > 0.01; q--) {
        double d = geo::distM(activeRoute[q - 1].lat, activeRoute[q - 1].lon, activeRoute[q].lat, activeRoute[q].lon);
        if (d >= rem) {
          double t = d > 0.001 ? rem / d : 0;
          aLat = activeRoute[q].lat + t * (activeRoute[q - 1].lat - activeRoute[q].lat);
          aLon = activeRoute[q].lon + t * (activeRoute[q - 1].lon - activeRoute[q].lon);
          rem = 0;
        } else { aLat = activeRoute[q - 1].lat; aLon = activeRoute[q - 1].lon; rem -= d; }
      }
      if (rem > 0.01) continue;
      rem = 8.0;
      double bLat = activeRoute[k].lat, bLon = activeRoute[k].lon;
      for (int q = k; q < j && rem > 0.01; q++) {
        double d = geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
        if (d >= rem) {
          double t = d > 0.001 ? rem / d : 0;
          bLat = activeRoute[q].lat + t * (activeRoute[q + 1].lat - activeRoute[q].lat);
          bLon = activeRoute[q].lon + t * (activeRoute[q + 1].lon - activeRoute[q].lon);
          rem = 0;
        } else { bLat = activeRoute[q + 1].lat; bLon = activeRoute[q + 1].lon; rem -= d; }
      }
      if (rem > 0.01) continue;
      double b1 = navBearing(aLat, aLon, activeRoute[k].lat, activeRoute[k].lon);
      double b2 = navBearing(activeRoute[k].lat, activeRoute[k].lon, bLat, bLon);
      double delta = b2 - b1;
      while (delta > 180) delta -= 360;
      while (delta < -180) delta += 360;
      double a = fabs(delta);
      if (a < minTurn) continue;
      int kd;
      if (a < 60.0) kd = delta > 0 ? NAV_SLIGHT_R : NAV_SLIGHT_L;
      else if (a < 130.0) kd = delta > 0 ? NAV_RIGHT : NAV_LEFT;
      else if (a < 165.0) kd = delta > 0 ? NAV_SHARP_R : NAV_SHARP_L;
      else kd = NAV_UTURN;
      // Only a true dogleg: the bend goes the other way from the turn at j.
      if (turnDir(kd) != -turnDir(jKind)) continue;
      kOut = k; kindOut = kd; toJ = dToJ;
      return true;
    }
    return false;
  };
  double s = sCur + geo::distM(pLat, pLon, activeRoute[bestI + 1].lat, activeRoute[bestI + 1].lon);
  double sFirst = 0;
  for (int j = bestI + 1; j < n - 1; j++) {
    if (j > bestI + 1) s += geo::distM(activeRoute[j - 1].lat, activeRoute[j - 1].lon, activeRoute[j].lat, activeRoute[j].lon);
    if (s < sCur + 0.5) continue;
    uint8_t xj = activeRoute[j].xing;
    uint8_t inClsJ = activeRoute[j].cls;
    uint8_t outClsJ = (j + 1 < n) ? activeRoute[j + 1].cls : 0;
    bool classChgJ = inClsJ != outClsJ;
    // Only real junctions (degree >= 3) or a road-type change can be a turn.
    if (!xj && !classChgJ) continue;
    int j2 = j;
    if (xj) {
      while (j2 + 1 < n - 1 && activeRoute[j2 + 1].xing &&
             geo::distM(activeRoute[j2].lat, activeRoute[j2].lon, activeRoute[j2 + 1].lat, activeRoute[j2 + 1].lon) <= 30.0)
        j2++;
    }
    int k = turnAt(j, j2);
    uint8_t inCls = activeRoute[j].cls;
    uint8_t outCls = (j2 + 1 < n) ? activeRoute[j2 + 1].cls : 0;
    // Walk straight across a main road (class 2) at a 4-way node.
    bool crossHere = (etaMode == 0 && j2 == j && (xj & 4) && k == NAV_NONE &&
                      inCls != 2 && outCls != 2 && inCls > 0 && outCls > 0);
    // Walk straight from a street into a path, or from a path onto a street.
    // This catches an entrance that is straight ahead (no bearing change), so
    // an obscure park or estate cut-through still gets a spoken cue.
    uint8_t straightCtx = CTX_NONE;
    if (etaMode == 0 && k == NAV_NONE && !crossHere) {
      if (inCls >= 2 && inCls != 5 && outCls == 5) straightCtx = CTX_ENTER_PATH;
      else if (inCls == 5 && outCls > 0 && outCls != 5) straightCtx = CTX_TO_ROAD;
    }
    bool ctxManoeuvre = crossHere || straightCtx != CTX_NONE;
    if (k != NAV_NONE || ctxManoeuvre) {
      uint8_t ctx = CTX_NONE;
      if (etaMode == 0) {
        if (crossHere) ctx = CTX_CROSS;
        else if (straightCtx != CTX_NONE) ctx = straightCtx;
        else if (inCls == 5 && outCls == 5 && (k == NAV_SLIGHT_L || k == NAV_SLIGHT_R) && xj) ctx = CTX_FORK;
        else if (inCls >= 2 && inCls != 5 && outCls == 5) ctx = CTX_ENTER_PATH;
        else if (inCls == 5 && outCls > 0 && outCls != 5) ctx = CTX_TO_ROAD;
      }
      int kk = (crossHere || straightCtx != CTX_NONE) ? NAV_STRAIGHT : k;
      if (res.kind == NAV_NONE) {
        int bk = -1, bkind = NAV_NONE; double bToJ = 0.0;
        if (!crossHere && xj && leadBend(j, k, bk, bkind, bToJ)) {
          res.kind = bkind; res.turnM = (s - sCur) - bToJ; res.turnId = bk; sFirst = s;
          res.junction = false; res.ctx = CTX_NONE; res.enterPath = false;
          res.nextKind = k; res.nextM = bToJ; res.nextId = j;
          return res;
        }
        res.kind = kk; res.turnM = s - sCur; res.turnId = j; sFirst = s;
        res.junction = false; res.ctx = ctx;
        res.enterPath = (ctx == CTX_ENTER_PATH);
        for (int q = j; q <= j2; q++) if ((activeRoute[q].xing & 3) >= 2) { res.junction = true; break; }
      } else {
        res.nextKind = kk; res.nextM = s - sFirst; res.nextId = j;
        return res;
      }
    }
    j = j2;
  }
  if (res.kind != NAV_NONE) return res;
  res.kind = NAV_STRAIGHT;
  res.turnM = res.remainM;
  return res;
}

static bool navIsManeuver(const NavResult &nav) {
  if (nav.kind == NAV_NONE || nav.kind == NAV_ARRIVE) return false;
  if (nav.kind == NAV_STRAIGHT) return nav.ctx == CTX_CROSS;
  return true;
}

static void dirIconLine(int cx, int cy, float s, const float *pt, int cnt, float hx, float hy, uint16_t col) {
  for (int i = 0; i + 1 < cnt; i++) {
    int x0 = cx + (int)lroundf(pt[i * 2] * s), y0 = cy + (int)lroundf(pt[i * 2 + 1] * s);
    int x1 = cx + (int)lroundf(pt[(i + 1) * 2] * s), y1 = cy + (int)lroundf(pt[(i + 1) * 2 + 1] * s);
    for (int o = -3; o <= 3; o++) view.drawLine(x0 + o, y0, x1 + o, y1, col);
    for (int o = -2; o <= 2; o++) view.drawLine(x0, y0 + o, x1, y1 + o, col);
  }
  float ex = pt[(cnt - 1) * 2], ey = pt[(cnt - 1) * 2 + 1];
  float px = -hy, py = hx;
  int tx = cx + (int)lroundf((ex + hx * 6.0f) * s), ty = cy + (int)lroundf((ey + hy * 6.0f) * s);
  int x1 = cx + (int)lroundf((ex + px * 5.0f) * s), y1 = cy + (int)lroundf((ey + py * 5.0f) * s);
  int x2 = cx + (int)lroundf((ex - px * 5.0f) * s), y2 = cy + (int)lroundf((ey - py * 5.0f) * s);
  view.fillTriangle(tx, ty, x1, y1, x2, y2, col);
}

static const char *navShortName(int kind) {
  switch (kind) {
    case NAV_LEFT: return "Left";
    case NAV_RIGHT: return "Right";
    case NAV_SLIGHT_L: return "Keep L";
    case NAV_SLIGHT_R: return "Keep R";
    case NAV_SHARP_L: return "Sharp L";
    case NAV_SHARP_R: return "Sharp R";
    case NAV_UTURN: return "U-turn";
    case NAV_ARRIVE: return "Arrive";
    default: return "Straight";
  }
}

static void drawTurnIcon(int cx, int cy, int kind, uint16_t col) {
  const float s = 2.0f;
  if (kind == NAV_ARRIVE) {
    int px = cx - 9, py = cy - 17;
    for (int o = -1; o <= 1; o++) view.drawLine(px + o, py, px + o, py + 36, col);
    view.fillTriangle(px + 2, py + 1, px + 2, py + 15, px + 25, py + 8, col);
    view.fillCircle(px, py + 37, 4, col);
    return;
  }
  static const float P_STRAIGHT[] = {0, 10, 0, -7};
  static const float P_LEFT[] = {0, 10, 0, -6, -11, -6};
  static const float P_RIGHT[] = {0, 10, 0, -6, 11, -6};
  static const float P_SL[] = {0, 10, 0, 2, -8, -6};
  static const float P_SR[] = {0, 10, 0, 2, 8, -6};
  static const float P_SHL[] = {2, 10, 2, 4, -10, 1};
  static const float P_SHR[] = {-2, 10, -2, 4, 10, 1};
  static const float P_UT[] = {0, 10, 0, -1, 3, -6, 8, -6, 11, -1, 11, 5};
  switch (kind) {
    case NAV_LEFT: dirIconLine(cx, cy, s, P_LEFT, 3, -1, 0, col); break;
    case NAV_RIGHT: dirIconLine(cx, cy, s, P_RIGHT, 3, 1, 0, col); break;
    case NAV_SLIGHT_L: dirIconLine(cx, cy, s, P_SL, 3, -0.707f, -0.707f, col); break;
    case NAV_SLIGHT_R: dirIconLine(cx, cy, s, P_SR, 3, 0.707f, -0.707f, col); break;
    case NAV_SHARP_L: dirIconLine(cx, cy, s, P_SHL, 3, -0.83f, 0.55f, col); break;
    case NAV_SHARP_R: dirIconLine(cx, cy, s, P_SHR, 3, 0.83f, 0.55f, col); break;
    case NAV_UTURN: dirIconLine(cx, cy, s, P_UT, 6, 0, 1, col); break;
    default: dirIconLine(cx, cy, s, P_STRAIGHT, 2, 0, -1, col); break;
  }
}


// Scan the voice folders once and match clip names without care for upper/lower case.
// This also finds clips if they sit in /map/voice/O-NAV-voice/ by mistake.
static const int VOICE_MAX = 200;
static const int VOICE_PACK_MAX = 192;  // voice.pak has 158 clips today; room for ~34 more
// Loose .pcm folder fallback only: allocated when no voice.pak exists, so
// the 11 KB array is not kept in RAM for the normal pack path.
static char (*voicePaths)[56] = nullptr;
static int voicePathCount = 0;
static bool voiceScanned = false;
static char voiceDirUsed[32] = "/map/voice";

// One-file voice pack "voice.pak": all clips in one file on the SD card.
// Layout: "CMPK", uint16 count (LE), then for each clip:
// 20 bytes name (no .pcm, zero padded), uint32 offset (LE), uint32 length (LE).
// Each clip at offset has the normal CMV1 header + 8-bit mono PCM.
// If a pack exists, it is used and loose .pcm files are ignored.
struct VoicePackEnt { char name[20]; uint32_t off; uint32_t len; };
static VoicePackEnt voicePackEnt[VOICE_PACK_MAX];
static int voicePackCount = 0;
static char voicePackFile[56] = "";

static bool stricmpEq(const char *a, const char *b) {
  while (*a && *b) {
    char ca = (char)tolower((unsigned char)*a), cb = (char)tolower((unsigned char)*b);
    if (ca != cb) return false;
    a++; b++;
  }
  return *a == 0 && *b == 0;
}

// Scan one folder. Also go down up to two subfolders, so a copied
// O-NAV-voice folder inside /map/voice still works.
static void voiceScanDir(const char *path, int depth) {
  File dir = SD.open(path, FILE_READ);
  if (!dir) return;
  if (!dir.isDirectory()) { dir.close(); return; }
  File e = dir.openNextFile();
  while (e) {
    const char *nm = e.name();
    const char *slash = strrchr(nm, '/');
    if (slash) nm = slash + 1;
    if (e.isDirectory()) {
      if (depth < 2 && nm[0] && strcmp(nm, ".") != 0 && strcmp(nm, "..") != 0) {
        char sub[72];
        snprintf(sub, sizeof(sub), "%s/%s", path, nm);
        e.close();
        voiceScanDir(sub, depth + 1);
      } else e.close();
    } else {
      size_t l = strlen(nm);
      if (voicePaths && voicePathCount < VOICE_MAX && l > 4 && stricmpEq(nm + l - 4, ".pcm")) {
        snprintf(voicePaths[voicePathCount], sizeof(voicePaths[0]), "%s/%s", path, nm);
        if (voicePathCount == 0) snprintf(voiceDirUsed, sizeof(voiceDirUsed), "%s", path);
        voicePathCount++;
      }
      e.close();
    }
    e = dir.openNextFile();
  }
  dir.close();
}

static void voiceScan() {
  voiceScanned = true;
  voicePathCount = 0;
  voicePackCount = 0;
  voicePackFile[0] = 0;
  strcpy(voiceDirUsed, "/map/voice");
  if (!sdOk) return;
  // Single pack file first (SD root or /map).
  const char *packs[] = {"/map/voice.pak", "/voice.pak", "/map/voice/voice.pak", "/map/Voice/voice.pak",
                         "/map/O-NAV-voice/voice.pak", "/map/o-nav-voice/voice.pak"};
  for (int pi = 0; pi < 6 && voicePackCount == 0; pi++) {
    if (!SD.exists(packs[pi])) continue;
    File f = SD.open(packs[pi], FILE_READ);
    if (!f) continue;
    uint8_t h[6];
    if (f.read(h, 6) == 6 && memcmp(h, "CMPK", 4) == 0) {
      int cnt = (int)h[4] | ((int)h[5] << 8);
      uint32_t fsz = (uint32_t)f.size();
      for (int i = 0; i < cnt && voicePackCount < VOICE_PACK_MAX; i++) {
        uint8_t e[28];
        if (f.read(e, 28) != 28) break;
        VoicePackEnt &pe = voicePackEnt[voicePackCount];
        memcpy(pe.name, e, 20);
        pe.name[19] = 0;
        memcpy(&pe.off, e + 20, 4);
        memcpy(&pe.len, e + 24, 4);
        if (pe.name[0] && pe.off >= 6 && pe.len >= 8 && pe.off + pe.len <= fsz) voicePackCount++;
      }
      if (voicePackCount > 0) {
        snprintf(voicePackFile, sizeof(voicePackFile), "%s", packs[pi]);
        snprintf(voiceDirUsed, sizeof(voiceDirUsed), "%s", packs[pi]);
      }
    }
    f.close();
  }
  if (voicePackCount > 0) return;
  if (!voicePaths) voicePaths = (char (*)[56])malloc(sizeof(char[56]) * VOICE_MAX);
  if (!voicePaths) return;
  const char *dirs[] = {"/map/voice", "/map/Voice", "/map/O-NAV-voice", "/map/o-nav-voice"};
  for (int di = 0; di < 4 && voicePathCount == 0; di++) voiceScanDir(dirs[di], 0);
}

static const VoicePackEnt *voicePackFind(const char *name) {
  if (!voiceScanned) voiceScan();
  for (int i = 0; i < voicePackCount; i++)
    if (stricmpEq(voicePackEnt[i].name, name)) return &voicePackEnt[i];
  return nullptr;
}

static const char *voiceFind(const char *name) {
  if (!voiceScanned) voiceScan();
  char want[24];
  snprintf(want, sizeof(want), "%s.pcm", name);
  for (int i = 0; i < voicePathCount; i++) {
    const char *nm = strrchr(voicePaths[i], '/');
    nm = nm ? nm + 1 : voicePaths[i];
    if (stricmpEq(nm, want)) return voicePaths[i];
  }
  return nullptr;
}

static bool voiceHaveClips() {
  if (!voiceScanned) voiceScan();
  return voicePackCount > 0 || voicePathCount > 0;
}
static bool voiceHasClip(const char *name) {
  if (!voiceScanned) voiceScan();
  return voicePackFind(name) != nullptr || voiceFind(name) != nullptr;
}
static int voiceClipCount() { if (!voiceScanned) voiceScan(); return voicePackCount > 0 ? voicePackCount : voicePathCount; }
static const char *voiceDirName() { if (!voiceScanned) voiceScan(); return voiceDirUsed; }

// Clip format: optional 6-byte header "CMV1" + uint16 sample rate (LE),
// then unsigned 8-bit mono PCM at that rate. Files without the header are
// old 8 kHz clips and still play. The new clips are 12 kHz for a clearer voice.
// Play up to 4 clips in order (later ones may be null), with a short silent
// gap between them. One malloc for all files, no realloc, and the old buffer
// is freed first, so it works with a small, fragmented heap.
// A missing clip is skipped: if one clip exists, it still plays.
// voiceErr: 1 not found, 2 open failed, 3 bad size, 4 no memory, 5 read failed.
// f1/f2 are a complete shorter phrase to use if the full prompt will not fit
// in free RAM. The old code dropped the last clip instead, which cut sentences
// off after words like "then" or "for".
static bool voicePlay(const char *c1, const char *c2, const char *c3 = nullptr, const char *c4 = nullptr,
                      const char *f1 = nullptr, const char *f2 = nullptr) {
  voiceErr[0] = 0;
  if (!voiceOn || !sdOk) return false;
  if (M5Cardputer.Speaker.isPlaying()) return false;
  // Keep the buffer between prompts and reuse it when it is big enough.
  // It is freed before routing (releaseVoiceBuf / playRerouteVoice), so the
  // router still gets that memory, but prompts no longer fragment the heap.
  const char *names[4] = {c1, c2, c3, c4};
  // Up to 4 clips. Pack clips use one open file for the whole prompt.
  bool fromPack[4] = {false, false, false, false};
  uint32_t pOff[4] = {0, 0, 0, 0};
  size_t pLen[4] = {0, 0, 0, 0};
  char paths[4][72];
  size_t offs[4] = {0, 0, 0, 0};
  size_t lens[4] = {0, 0, 0, 0};
  int used = 0, err = 0, errIdx = -1;
  uint32_t rate = 0;
  size_t total = 0;
  // 66 KB covers worst-case 4-clip prompts ("In 150 m, U-turn, then...").
  const size_t MAX_CLIP = 30000, MAX_TOTAL = 66000;
  File packF;
  auto closePack = [&]() { if (packF) packF.close(); };
  for (int i = 0; i < 4; i++) {
    if (!names[i]) break;
    const VoicePackEnt *pe = voicePackFind(names[i]);
    File f;
    size_t sz = 0;
    char lp[72] = "";
    if (pe) {
      if (!packF) packF = SD.open(voicePackFile, FILE_READ);
      if (!packF || !packF.seek(pe->off)) { if (!err) { err = 2; errIdx = i; } continue; }
      sz = pe->len;
    } else {
      const char *p = voiceFind(names[i]);
      char direct[72];
      if (!p) {
        snprintf(direct, sizeof(direct), "/map/voice/%s.pcm", names[i]);
        if (SD.exists(direct)) p = direct;
        else {
          snprintf(direct, sizeof(direct), "/map/voice/O-NAV-voice/%s.pcm", names[i]);
          if (SD.exists(direct)) p = direct;
        }
      }
      if (!p) { if (!err) { err = 1; errIdx = i; } continue; }
      f = SD.open(p, FILE_READ);
      if (!f) { if (!err) { err = 2; errIdx = i; } continue; }
      sz = f.size();
      snprintf(lp, sizeof(lp), "%s", p);
    }
    uint32_t r = 8000;
    size_t off = 0;
    uint8_t hdr[6];
    File &rf = pe ? packF : f;
    int hr = rf.read(hdr, 6);
    if (hr == 6 && memcmp(hdr, "CMV1", 4) == 0) {
      r = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8);
      if (r < 4000 || r > 32000) { f.close(); if (!err) { err = 3; errIdx = i; } continue; }
      off = 6;
    }
    size_t data = sz > off ? sz - off : 0;
    if (data < 8 || data > MAX_CLIP) { f.close(); if (!err) { err = 3; errIdx = i; } continue; }
    if (rate == 0) rate = r;
    else if (rate != r) { f.close(); if (!err) { err = 3; errIdx = i; } continue; }  // mixed formats
    size_t gap = used > 0 ? (size_t)(rate / 7) : 0;  // about 140 ms between clips
    if (total + gap + data > MAX_TOTAL) { f.close(); if (!err) { err = 3; errIdx = i; } continue; }
    if (pe) { fromPack[used] = true; pOff[used] = pe->off; pLen[used] = sz; }
    paths[used][0] = 0;
    if (lp[0]) snprintf(paths[used], sizeof(paths[used]), "%s", lp);
    offs[used] = off;
    lens[used] = data;
    total += gap + data;
    used++;
    if (!pe) f.close();
  }
  if (used == 0) {
    closePack();
    if (err == 1) {
      if (!voiceHaveClips()) snprintf(voiceErr, sizeof(voiceErr), "No voice.pak in /map");
      else snprintf(voiceErr, sizeof(voiceErr), "No clip %s (%d found)", names[errIdx], voiceClipCount());
    } else if (err == 2) snprintf(voiceErr, sizeof(voiceErr), "Open fail %s.pcm", names[errIdx]);
    else if (err == 3) snprintf(voiceErr, sizeof(voiceErr), "Bad size %s.pcm", names[errIdx]);
    else snprintf(voiceErr, sizeof(voiceErr), "No clip %s", c1);
    return false;
  }
  size_t gap = (size_t)(rate / 7);
  uint8_t *buf = nullptr;
  if (voiceBuf && voiceBufCap >= total) {
    buf = voiceBuf;
  } else {
    if (voiceBuf) { free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0; }
    buf = (uint8_t *)malloc(total);
    if (buf) voiceBufCap = total;
  }
  if (!buf && f1) {
    // Not enough free RAM for the full prompt: play a complete shorter phrase
    // (then, if needed, just the final action), never half a sentence.
    closePack();
    const char *nf = (f2 && f1 != f2) ? f2 : nullptr;
    return voicePlay(f1, f2, nullptr, nullptr, nf, nullptr);
  }
  if (!buf) {
    closePack();
    snprintf(voiceErr, sizeof(voiceErr), "Low RAM voice (heap %luK)", (unsigned long)(ESP.getFreeHeap() / 1024));
    return false;
  }
  size_t len = 0;
  bool readFail = false;
  for (int i = 0; i < used; i++) {
    if (i > 0) { memset(buf + len, 128, gap); len += gap; }
    int rd = 0;
    if (fromPack[i]) {
      if (packF && packF.seek(pOff[i] + offs[i])) rd = packF.read(buf + len, lens[i]);
    } else {
      File f = SD.open(paths[i], FILE_READ);
      if (f && f.seek(offs[i])) rd = f.read(buf + len, lens[i]);
      if (f) f.close();
    }
    if (rd <= 0) { readFail = true; break; }
    len += (size_t)rd;
  }
  closePack();
  if (readFail) {
    free(buf);
    if (buf == voiceBuf) { voiceBuf = nullptr; voiceBufCap = 0; }
    snprintf(voiceErr, sizeof(voiceErr), "Read fail %s.pcm", names[0]);
    return false;
  }
  if (err == 2) snprintf(voiceErr, sizeof(voiceErr), "Open fail %s.pcm", names[errIdx]);
  else if (err == 3) snprintf(voiceErr, sizeof(voiceErr), "Bad size %s.pcm", names[errIdx]);
  voiceBuf = buf;
  M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
  if (!M5Cardputer.Speaker.playRaw(buf, len, rate, false, 1, -1, true)) {
    snprintf(voiceErr, sizeof(voiceErr), "Speaker failed (heap %luK)", (unsigned long)(ESP.getFreeHeap() / 1024));
    return false;
  }
  return true;
}

static const char *voiceTurnClip(int kind) {
  switch (kind) {
    case NAV_SLIGHT_L: return voiceHasClip("a_keep_l") ? "a_keep_l" : "a_slight_l";
    case NAV_SLIGHT_R: return voiceHasClip("a_keep_r") ? "a_keep_r" : "a_slight_r";
    case NAV_LEFT: return "a_left";
    case NAV_RIGHT: return "a_right";
    case NAV_SHARP_L: return "a_sharp_l";
    case NAV_SHARP_R: return "a_sharp_r";
    case NAV_UTURN: return "a_uturn";
    default: return nullptr;
  }
}

// Fork and path hints use the extra context clips when they exist.
static const char *voiceActionClip(int kind, uint8_t ctx) {
  if (ctx == CTX_FORK) {
    if (kind == NAV_SLIGHT_L && voiceHasClip("c_fork_l")) return "c_fork_l";
    if (kind == NAV_SLIGHT_R && voiceHasClip("c_fork_r")) return "c_fork_r";
  }
  return voiceTurnClip(kind);
}

// How often to give a fresh reassurance prompt on a long leg (ms).
static uint32_t voiceRemindMs() { return etaMode == 0 ? 60000u : (etaMode == 1 ? 45000u : 40000u); }
// Say "then <next turn>" when two turns are this close together (metres).
static double voiceThenM() { return etaMode == 0 ? 35.0 : (etaMode == 1 ? 250.0 : 1000.0); }

// Map a distance in metres to a spoken distance bucket. The same bucket
// number drives "In X" prompts, "for X" straight prompts and reminders.
static int voiceBucket(double d, const char **dc, const char **fc) {
  static const char *DUK[] = {nullptr, "d_50y", "d_100y", "d_150y", "d_200y", "d_300y", "d_400y", "d_500y", "d_600y", "d_700y", "d_800y", "d_900y", "d_1000y", "d_halfm", "d_1m", "d_2m", "d_5m", "d_10m"};
  static const char *FUK[] = {nullptr, "f_50y", "f_100y", "f_150y", "f_200y", "f_300y", "f_400y", "f_500y", "f_600y", "f_700y", "f_800y", "f_900y", "f_1000y", "f_halfm", "f_1m", "f_2m", "f_5m", "f_10m"};
  static const char *DMET[] = {nullptr, "d_50", "d_100", "d_150", "d_200", "d_300", "d_400", "d_500", "d_600", "d_700", "d_800", "d_900", "d_1k", "d_2k", "d_5k", "d_10k"};
  static const char *FMET[] = {nullptr, "f_50", "f_100", "f_150", "f_200", "f_300", "f_400", "f_500", "f_600", "f_700", "f_800", "f_900", "f_1k", "f_2k", "f_5k", "f_10k"};
  int b;
  if (d < turnNowM()) b = 0;
  else if (ukUnits) {
    // UK: 50/100 yard steps to 1000 yards, then miles.
    if (d < 55.0) b = 1;
    else if (d < 110.0) b = 2;
    else if (d < 185.0) b = 3;
    else if (d < 275.0) b = 4;
    else if (d < 365.0) b = 5;
    else if (d < 455.0) b = 6;
    else if (d < 545.0) b = 7;
    else if (d < 640.0) b = 8;
    else if (d < 730.0) b = 9;
    else if (d < 820.0) b = 10;
    else if (d < 910.0) b = 11;
    else if (d < 1015.0) b = 12;
    else if (d < 1250.0) b = 13;   // half a mile
    else if (d < 2500.0) b = 14;   // 1 mile
    else if (d < 5500.0) b = 15;   // 2 miles
    else if (d < 11000.0) b = 16;  // 5 miles
    else b = 17;                   // 10 miles
  } else {
    // Metric: 50 m steps to 900 m, then kilometres.
    if (d < 55.0) b = 1;
    else if (d < 110.0) b = 2;
    else if (d < 185.0) b = 3;
    else if (d < 240.0) b = 4;
    else if (d < 340.0) b = 5;
    else if (d < 440.0) b = 6;
    else if (d < 540.0) b = 7;
    else if (d < 640.0) b = 8;
    else if (d < 740.0) b = 9;
    else if (d < 840.0) b = 10;
    else if (d < 940.0) b = 11;
    else if (d < 1500.0) b = 12;   // 1 km
    else if (d < 3500.0) b = 13;   // 2 km
    else if (d < 7500.0) b = 14;   // 5 km
    else b = 15;                   // 10 km
  }
  if (dc) *dc = b == 0 ? nullptr : (ukUnits ? DUK[b] : DMET[b]);
  if (fc) *fc = b == 0 ? nullptr : (ukUnits ? FUK[b] : FMET[b]);
  return b;
}

// Spoken ETA: "Estimated arrival time" + "twelve minutes" (or "about one hour").
static const char *voiceEtaClip(int mins, char *buf, size_t n) {
  if (mins < 1) mins = 1;
  if (mins <= 59) snprintf(buf, n, "e_%d", mins);
  else {
    int h = (mins + 30) / 60;
    if (h < 1) h = 1;
    if (h > 6) h = 6;
    snprintf(buf, n, "e_h%d", h);
  }
  return buf;
}
// Say the ETA once: at the start of the journey and after a reroute.
// Like a Garmin, it does not repeat it on the way. Never interrupts a turn
// prompt and never talks just before a turn.
static void voiceEtaTick(const NavResult &nav) {
  if (!voiceOn || activeRoute.size() < 2 || voiceEtaNext != 0) return;
  uint32_t now = millis();
  if (M5Cardputer.Speaker.isPlaying()) return;
  if (now - voiceLastMs < 2200) return;
  double guard = etaMode == 2 ? 90.0 : 25.0;
  if (!voiceEtaForce && nav.kind != NAV_STRAIGHT && nav.kind != NAV_NONE && nav.kind != NAV_ARRIVE &&
      nav.turnM < turnNowM() + guard) return;
  int m = nav.etaMin;
  if (m < 1) m = 1;
  char nm[8];
  voiceEtaClip(m, nm, sizeof(nm));
  if (!voiceHasClip("a_eta") || !voiceHasClip(nm)) { voiceEtaNext = -1; voiceEtaForce = false; return; }
  if (voicePlay("a_eta", nm, nullptr, nullptr, "a_eta", nullptr)) {
    voiceEtaNext = -1;  // one time only
    voiceEtaForce = false;
  } else if (voiceErr[0]) {
    voiceEtaNext = -1;
    voiceEtaForce = false;
    showToast(voiceErr);
  }
}

static void voiceTick(const NavResult &nav) {
  if (!voiceOn) return;
  uint32_t now = millis();
  int kind = nav.kind;
  // A straight instruction with a context (cross, straight into/out of a path).
  bool ctxNav = (kind == NAV_STRAIGHT && nav.ctx != CTX_NONE);
  if (kind == NAV_NONE) { voiceLastKind = kind; return; }
  if (kind == NAV_ARRIVE) {
    voiceAlmost = false;
    if (voiceLastKind != NAV_ARRIVE && now - voiceLastMs > 1500) {
      const char *clip = destSide < 0 ? "a_dest_left" : (destSide > 0 ? "a_dest_right" : "a_arrive");
      if (!voiceHasClip(clip)) clip = "a_arrive";
      if (voicePlay(clip, nullptr)) {
        voiceLastKind = NAV_ARRIVE; voiceLastBucket = 0; voiceLastTurn = -1; voiceLastMs = now;
      } else if (voiceErr[0]) showToast(voiceErr);
    }
    return;
  }
  // One gentle warning just before the end, once the last turn is done.
  double warnM = etaMode == 0 ? 70.0 : (etaMode == 1 ? 140.0 : 300.0);
  if (nav.remainM > warnM + 200.0) voiceAlmost = false;
  if (kind == NAV_STRAIGHT && !ctxNav && !voiceAlmost && nav.remainM <= warnM && nav.remainM > 12.0) {
    if (now - voiceLastMs >= 1500) {
      const char *c = voiceHasClip("a_almost") ? "a_almost"
                      : (destSide < 0 ? "a_dest_left" : (destSide > 0 ? "a_dest_right" : "a_arrive"));
      if (!voiceHasClip(c)) c = "a_arrive";
      if (voicePlay(c, nullptr)) {
        voiceAlmost = true; voiceLastMs = now;
        voiceLastKind = NAV_STRAIGHT; voiceLastBucket = 0; voiceLastTurn = nav.turnId;
        return;
      }
    }
  }
  if (kind == NAV_STRAIGHT && !ctxNav) {
    bool newTurn = (voiceLastKind != NAV_STRAIGHT) || (nav.turnId != voiceLastTurn);
    if (newTurn) {
      if (now - voiceLastMs < 1500) return;
      bool hasStraight = voiceHasClip("a_straight");
      const char *base = hasStraight ? "a_straight" : "a_continue";
      const char *dc = nullptr, *fc = nullptr;
      voiceBucket(nav.remainM, &dc, &fc);
      bool played;
      // "Go straight for 400 yards." (falls back to plain "Go straight".)
      if (hasStraight && fc && nav.remainM > 45.0 && voiceHasClip(fc)) played = voicePlay(base, fc, nullptr, nullptr, base, nullptr);
      else played = voicePlay(base, nullptr);
      if (played) {
        voiceLastKind = NAV_STRAIGHT; voiceLastBucket = 0; voiceLastTurn = nav.turnId; voiceLastMs = now;
      } else if (voiceErr[0]) showToast(voiceErr);
      return;
    }
    // Regular reassurance on long straight legs: "Continue straight".
    if (now - voiceLastMs >= voiceRemindMs() && nav.remainM > 120.0) {
      const char *clip = voiceHasClip("a_continue") ? "a_continue" : "a_straight";
      if (voicePlay(clip, nullptr)) voiceLastMs = now;
    }
    return;
  }
  const char *act;
  if (kind == NAV_STRAIGHT) {
    if (nav.ctx == CTX_ENTER_PATH) act = voiceHasClip("c_footpath") ? "c_footpath" : "a_straight";
    else if (nav.ctx == CTX_TO_ROAD) act = voiceHasClip("c_to_road") ? "c_to_road" : "a_straight";
    else if (nav.ctx == CTX_CROSS) act = voiceHasClip("c_cross") ? "c_cross" : "a_straight";
    else act = "a_straight";
  } else act = voiceActionClip(kind, nav.ctx);
  if (!act) return;
  double d = nav.turnM;
  if (d > 20000.0) {
    // The next turn is far away: say one opening "Continue straight" for it.
    bool first = (voiceLastKind != NAV_STRAIGHT) || (nav.turnId != voiceLastTurn);
    if (first && now - voiceLastMs >= 1500) {
      const char *clip = voiceHasClip("a_continue") ? "a_continue" : "a_straight";
      if (voicePlay(clip, nullptr)) {
        voiceLastKind = NAV_STRAIGHT; voiceLastBucket = 0; voiceLastTurn = nav.turnId; voiceLastMs = now;
      }
    }
    return;
  }
  const char *dclip = nullptr, *fclip = nullptr;
  int bucket = voiceBucket(d, &dclip, &fclip);
  // A new turn is a new kind OR a new turn vertex (two lefts in a row count).
  bool newTurn = (kind != voiceLastKind) || (nav.turnId != voiceLastTurn);
  // A new turn replaces an old prompt that is still playing (turn taken early).
  if (voiceLastTurn >= 0 && nav.turnId != voiceLastTurn && M5Cardputer.Speaker.isPlaying())
    M5Cardputer.Speaker.stop();
  bool closer = bucket < voiceLastBucket;
  bool keep = (kind == NAV_SLIGHT_L || kind == NAV_SLIGHT_R);
  bool remind = !newTurn && (now - voiceLastMs >= voiceRemindMs());
  // If another turn follows closely, add "then <next action>".
  const char *act2 = nullptr;
  bool then = false;
  int thenMaxB = etaMode == 2 ? 10 : 6;
  if (bucket != 0 && bucket <= thenMaxB && nav.nextKind > NAV_NONE && nav.nextKind < NAV_ARRIVE &&
      nav.nextM > 0.0 && nav.nextM <= voiceThenM() && voiceHasClip("a_then")) {
    act2 = voiceTurnClip(nav.nextKind);
    if (act2) then = true;
  }
  if (keep) {
    // "Keep left/right" is an immediate fork hint, not a counted turn.
    // Only near the fork: at about 150 m, at about 50 m, and at the fork.
    if (bucket > 3) return;
    if (!newTurn && bucket > 1) return;
    if (!newTurn && bucket == voiceLastBucket) return;
    if (now - voiceLastMs < 1500) return;
    const char *pc = voiceHasClip("c_footpath") ? "c_footpath" : (voiceHasClip("a_straight") ? "a_straight" : nullptr);
    bool pathAfter = nav.enterPath && !then && pc && voiceHasClip("a_then");
    bool played = (bucket != 0 && then) ? voicePlay(act, "a_then", act2, nullptr, act, act2)
                  : (pathAfter ? voicePlay(act, "a_then", pc, nullptr, act, nullptr)
                               : voicePlay(act, nullptr));
    if (!played) { if (voiceErr[0]) showToast(voiceErr); return; }
    voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now;
    return;
  }
  // Walk mode, close turn (under 35 m): never say "In 50 yards", because it
  // can appear right after the last turn. Chain it as "<action>, then
  // <next>" with no distance, or wait for the "Now" prompt at 12 m.
  if (etaMode == 0 && newTurn && bucket == 1 && d < voiceThenM()) {
    if (!then) return;
    if (now - voiceLastMs < 1500) return;
    bool np = voicePlay(act, "a_then", act2, nullptr, act, act2);
    if (!np) { if (voiceErr[0]) showToast(voiceErr); return; }
    voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now;
    return;
  }
  // First time we see a turn far enough away: "Go straight for 800 yards,
  // then turn left." This is the Google/Apple style opening prompt after
  // the previous turn, then normal ">In 400 yards, turn left" updates follow.
  bool intro = newTurn && bucket >= 2 && fclip && voiceHasClip(fclip) &&
               voiceHasClip("a_straight") && voiceHasClip("a_then") &&
               !then && !ctxNav && nav.ctx != CTX_TO_ROAD;
  if (!newTurn && !closer && !(remind && bucket >= 1)) return;
  if (now - voiceLastMs < 1500) return;
  bool walkCycle = etaMode != 2;
  bool played;
  if (bucket == 0) {
    // At the turn: "Turn right. Now." for every mode.
    played = voicePlay(act, "d_now");
  } else if (intro) {
    played = voicePlay("a_straight", fclip, "a_then", act, dclip, act);
  } else if (then) {
    // Close double turn: "In 200 yards, turn left, then turn right."
    played = voicePlay(dclip, act, "a_then", act2, dclip, act);
  } else if (!ctxNav && nav.enterPath && voiceHasClip("a_then") && (voiceHasClip("c_footpath") || voiceHasClip("a_straight"))) {
    // Entering a path: "Turn right, then take the footpath."
    const char *pc = voiceHasClip("c_footpath") ? "c_footpath" : "a_straight";
    played = voicePlay(dclip, act, "a_then", pc, dclip, act);
  } else if (!ctxNav && nav.ctx == CTX_TO_ROAD && voiceHasClip("c_to_road") && voiceHasClip("a_then")) {
    // Leaving a path for a street: "In 50 yards, follow the path to the road,
    // then turn right." Far prompts drop the distance so the 4-clip buffer
    // limit is never exceeded.
    if (bucket <= 2) played = voicePlay(dclip, "c_to_road", "a_then", act, dclip, act);
    else played = voicePlay("c_to_road", "a_then", act, nullptr, act, nullptr);
  } else if (walkCycle && bucket <= 5 && nav.junction && voiceHasClip("a_next_junction")) {
    // Walking and cycling: name the junction so it is easy to follow.
    played = voicePlay(dclip, "a_next_junction", act, nullptr, dclip, act);
  } else {
    played = voicePlay(dclip, act);
  }
  if (!played) { if (voiceErr[0]) showToast(voiceErr); return; }
  voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now;
}

static void drawDirView() {
  uint16_t bg = darkNow ? H_BG : 0xFFFF;
  uint16_t fg = darkNow ? H_TEXT : 0x0000;
  uint16_t dim = darkNow ? H_DIM : 0x6B4D;
  uint16_t panel = darkNow ? H_PANEL : 0xEF5D;
  uint16_t accent = darkNow ? H_ACCENT : 0x05E0;
  view.fillSprite(bg);
  view.setFont(&fonts::Font0);
  if (activeRoute.empty()) {
    drawHeader("Directions");
    view.setTextColor(dim);
    view.setCursor(14, 32); view.print("No route yet");
    view.setCursor(14, 48); view.print("Home > Go to, then pick a place");
    view.setCursor(14, 64); view.print("Press R for the map");
    return;
  }
  double cLat = activeRoute[0].lat, cLon = activeRoute[0].lon;
  bool haveCur = motion.live();
  if (haveCur) { cLat = motion.lat(); cLon = motion.lon(); }
  NavResult nav = computeNav(cLat, cLon, haveCur);

  const char *msg;
  switch (nav.kind) {
    case NAV_LEFT: msg = "Turn left"; break;
    case NAV_RIGHT: msg = "Turn right"; break;
    case NAV_SLIGHT_L: msg = "Keep left"; break;
    case NAV_SLIGHT_R: msg = "Keep right"; break;
    case NAV_SHARP_L: msg = "Sharp left"; break;
    case NAV_SHARP_R: msg = "Sharp right"; break;
    case NAV_UTURN: msg = "U-turn"; break;
    case NAV_ARRIVE: msg = destSide < 0 ? "Dest left" : (destSide > 0 ? "Dest right" : "Arrived"); break;
    default: msg = "Go straight"; break;
  }
  if (nav.ctx == CTX_CROSS) msg = "Cross road";
  else if (nav.kind == NAV_STRAIGHT && nav.ctx == CTX_ENTER_PATH) msg = "Take footpath";
  else if (nav.kind == NAV_STRAIGHT && nav.ctx == CTX_TO_ROAD) msg = "Path to road";
  uint16_t iconCol = (nav.kind == NAV_ARRIVE) ? C_HOME : (nav.kind == NAV_STRAIGHT ? fg : accent);
  uint16_t msgCol = (nav.kind == NAV_ARRIVE) ? C_HOME : (nav.kind == NAV_STRAIGHT ? fg : accent);

  // Left card: big turn arrow. Right side: clear text hierarchy.
  view.fillSmoothRoundRect(5, 5, 62, 84, 10, panel);
  view.drawRoundRect(5, 5, 62, 84, 10, darkNow ? H_LINE : 0xC618);
  view.fillSmoothRoundRect(29, 7, 14, 2, 1, accent);
  drawTurnIcon(36, 46, nav.kind, iconCol);

  char mfit[32];
  view.setFont(&fonts::FreeSansBold9pt7b);
  fitText(view, msg, 158, mfit, sizeof(mfit));
  view.setTextColor(msgCol);
  view.setCursor(74, 4);
  view.print(mfit);

  char d[24];
  view.setFont(&fonts::FreeSansBold12pt7b);
  if (nav.kind == NAV_ARRIVE) {
    view.setTextColor(C_HOME);
    view.setCursor(74, 20);
    view.print("Arrive");
  } else if (nav.turnM < turnNowM()) {
    view.setTextColor(darkNow ? H_WARN : 0xE5A000);
    view.setCursor(74, 20);
    view.print("NOW");
  } else {
    char db[24];
    fmtDist((float)(nav.turnM / 1000.0), db);
    snprintf(d, sizeof(d), "in %s", db);
    view.setTextColor(fg);
    view.setCursor(74, 20);
    view.print(d);
  }

  view.setFont(&fonts::Font0);
  char rd[20], eb[16], tb[12], line[56];
  fmtDist((float)(nav.remainM / 1000.0), rd);
  int mins = nav.etaMin;
  fmtEta(mins, eb, sizeof(eb));
  bool hc = localClockPlus(mins, tb, sizeof(tb));
  if (hc) snprintf(line, sizeof(line), "%s left  %s  %s", rd, eb, tb);
  else snprintf(line, sizeof(line), "%s left  %s", rd, eb);
  view.setTextColor(darkNow ? H_CYAN : 0x041F);
  view.setCursor(74, 46);
  view.print(line);

  char lb[48];
  if (nav.nextKind > NAV_NONE && nav.nextKind < NAV_ARRIVE) {
    // Garmin-style preview of the turn after the next one.
    char d2[20];
    fmtDist((float)(nav.nextM / 1000.0), d2);
    snprintf(lb, sizeof(lb), "then %s %s", navShortName(nav.nextKind), d2);
    view.setTextColor(darkNow ? H_CYAN : 0x041F);
  } else {
    fitText(view, pinName[0] ? pinName : "Destination", 156, lb, sizeof(lb));
    view.setTextColor(dim);
  }
  view.setCursor(74, 59);
  view.print(lb);

  view.setTextColor(dim);
  view.setCursor(74, 74);
  if (!motion.live()) { view.setTextColor(H_WARN); view.print("No fix (last pos)"); }
  else if (motion.deadReckoning()) { view.setTextColor(H_WARN); view.print("GPS lost: DR"); }
  else if (!activeRouteIsStreet) { view.setTextColor(H_WARN); view.print("No roads: direct"); }
  else {
    view.setTextColor(darkNow ? H_MINT : 0x0468);
    view.print(ETA_NAMES[etaMode]);
    view.print(" mode");
    view.setTextColor(dim);
    if (!voiceOn) view.print("  voice off");
    else if (!voiceHaveClips()) view.print("  no voice");
  }

  // Live speed, right side above the progress bar.
  if (motion.live()) {
    char sp[16];
    float kmh = motion.speedKmh();
    if (ukUnits) snprintf(sp, sizeof(sp), "%.0f mph", kmh * 0.621371f);
    else snprintf(sp, sizeof(sp), "%.0f km/h", kmh);
    view.setFont(&fonts::Font0);
    view.setTextColor(darkNow ? H_ORANGE : 0xE5A000);
    view.setCursor(SCR_W - 8 - view.textWidth(sp), 86);
    view.print(sp);
  }

  // Progress bar (rounded ends).
  int bx = 10, bw = SCR_W - 20, by = 96, bh = 7;
  view.fillSmoothRoundRect(bx, by, bw, bh, 3, darkNow ? 0x2104 : 0xD69A);
  double prog = nav.totalM > 1.0 ? (nav.totalM - nav.remainM) / nav.totalM : 0;
  if (prog < 0) prog = 0;
  if (prog > 1) prog = 1;
  int fill = (int)(bw * prog);
  if (fill > 0) view.fillSmoothRoundRect(bx, by, fill < bh ? bh : fill, bh, 3, accent);
}


// Push a bar sprite to the screen only when its pixels changed. The bars
// are drawn every 500 ms; when the text is the same this saves a display
// transfer (about 12 KB/s of SPI traffic) without changing anything.
static uint32_t lastTopHash = 0, lastBotHash = 0;
static bool topBarValid = false, botBarValid = false;
static uint32_t barHash(M5Canvas &c) {
  const uint8_t *b = (const uint8_t *)c.getBuffer();
  if (!b) return 0;
  size_t n = (size_t)c.width() * (size_t)c.height() * 2;
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
  return h;
}
static void pushBar(M5Canvas &c, int x, int y, uint32_t &last, bool &valid) {
  uint32_t h = barHash(c);
  if (!valid || h != last) {
    c.pushSprite(x, y);
    last = h;
    valid = true;
  }
}

static void drawBars() {
  // Home and the guidance screen are full-bleed: no top or bottom bars.
  if (page == PAGE_HOME || (page == 0 && dirMode)) {
    topBar.fillSprite(H_BG);
    botBar.fillSprite(H_BG);
    pushBar(topBar, 0, 0, lastTopHash, topBarValid);
    pushBar(botBar, 0, TOP_H + MAP_H, lastBotHash, botBarValid);
    return;
  }

  topBar.fillSprite(C_BAR);
  topBar.setFont(&fonts::Font0);
  topBar.setCursor(2, 1);
  bool alive = gnss.lastByteMs && millis() - gnss.lastByteMs < 3000;
  if (!sdOk) { topBar.setTextColor(C_BAD); topBar.print("NoSD "); }
  if (!alive) { topBar.setTextColor(C_BAD); topBar.print("NoGPS"); }
  else if (motion.gpsFresh()) { topBar.setTextColor(C_OK); topBar.print("FIX"); }
  else if (motion.deadReckoning()) { topBar.setTextColor(C_WARN); topBar.print("DR"); }
  else { topBar.setTextColor(C_WARN); topBar.print("SEARCH"); }
  char s[40];
  topBar.setTextColor(C_TEXT);
  sprintf(s, " Sat%d/%d", gnss.fix.valid ? gnss.fix.satsUsed : 0, gnss.visibleCount());
  topBar.print(s);
  static const char *PN[] = {"", "Settings", "Info", "Help", "Find", "Where to", "Home", "", "", "Saved"};
  if (page == 0) {
    if (dirMode) sprintf(s, " Guide");
    else if (isGlobe(vLevel)) sprintf(s, " Atlas%d", vLevel + 1);
    else sprintf(s, " Z%d", mapZ(vLevel));
  } else sprintf(s, " %s", PN[page < 10 ? page : 0]);
  topBar.setTextColor(0x9EFF);
  topBar.print(s);

  int y, mo, d, h, mi, sc;
  char r[24] = "";
  if (localTimeStr(r, true)) strcat(r, " ");
  int bat = M5Cardputer.Power.getBatteryLevel();
  if (bat >= 0 && bat <= 100) sprintf(r + strlen(r), "%d%%", bat);
  topBar.setTextColor(C_TEXT);
  topBar.setCursor(SCR_W - topBar.textWidth(r) - 2, 1);
  topBar.print(r);
  topBar.drawFastHLine(0, TOP_H - 1, SCR_W, H_LINE);
  pushBar(topBar, 0, 0, lastTopHash, topBarValid);


  botBar.fillSprite(C_BAR);
  botBar.setFont(&fonts::Font0);
  botBar.setCursor(2, 0);
  // Travel mode stays visible at the right end of the bottom bar.
  const char *modeName = ETA_NAMES[etaMode];
  int modeW = botBar.textWidth(modeName);
  int availW = SCR_W - modeW - 12;
  auto printL = [&](const char *s) {
    char o[128];
    fitText(botBar, s, availW, o, sizeof(o));
    botBar.print(o);
  };
  if (millis() < toastUntil) {
    botBar.setTextColor(C_WARN);
    printL(toast);
  } else if (page == PAGE_SEARCH && sCount && (sQuery[0] || sNearby) && !sPending) {
    botBar.setTextColor(H_DIM);
    printL("Enter: route   ; . pick   Del: back");
  } else if (page == PAGE_SEARCH) {
    botBar.setTextColor(H_DIM);
    printL("; . pick   Enter go   Del back");
  } else if (page == PAGE_COORD) {
    botBar.setTextColor(H_DIM);
    if (coordMode == 1) printL("Enter: next   Del: back");
    else printL("Enter: go  Del: del/back  N: coords");
  } else if (page == PAGE_SAVED) {
    botBar.setTextColor(H_DIM);
    printL("; . pick   Enter route   Del back");
  } else if (page == 1) {
    botBar.setTextColor(H_DIM);
    printL("Press a key to change a setting");
  } else if (page == 2 || page == 3) {
    botBar.setTextColor(H_DIM);
    printL("Del: back");
  } else if (page == 0 && !activeRoute.empty() && (dirMode || motion.live())) {
    // Guidance bar: next turn and distance, in guide mode and on the map.
    if (!motion.live()) {
      botBar.setTextColor(activeRouteIsStreet ? C_OK : C_WARN);
      char line[96], out[96];
      snprintf(line, sizeof(line), activeRouteIsStreet ? "Route ready  %s" : "No road route  %s", pinName[0] ? pinName : "Destination");
      fitText(botBar, line, availW, out, sizeof(out));
      botBar.print(out);
    } else {
      double cLat = motion.lat(), cLon = motion.lon();
      NavResult nav = computeNav(cLat, cLon, true);
      const char *tn;
      switch (nav.kind) {
        case NAV_LEFT: tn = "Left"; break;
        case NAV_RIGHT: tn = "Right"; break;
        case NAV_SLIGHT_L: tn = "Keep L"; break;
        case NAV_SLIGHT_R: tn = "Keep R"; break;
        case NAV_SHARP_L: tn = "Sharp L"; break;
        case NAV_SHARP_R: tn = "Sharp R"; break;
        case NAV_UTURN: tn = "U-turn"; break;
        case NAV_ARRIVE: tn = destSide < 0 ? "Dest left" : (destSide > 0 ? "Dest right" : "Arrive"); break;
        default: tn = "Straight"; break;
      }
      char td[20], rd[20];
      if (nav.kind == NAV_ARRIVE) td[0] = 0;
      else if (nav.turnM < turnNowM()) strcpy(td, "NOW");
      else fmtDist((float)(nav.turnM / 1000.0), td);
      fmtDist((float)(nav.remainM / 1000.0), rd);
      botBar.setTextColor(activeRouteIsStreet ? 0x07E0 : C_WARN);
      char line[128], out[128];
      if (nav.nextKind > NAV_NONE && nav.nextKind < NAV_ARRIVE) {
        if (nav.kind == NAV_ARRIVE) snprintf(line, sizeof(line), "%s  then %s  %s", tn, navShortName(nav.nextKind), rd);
        else snprintf(line, sizeof(line), "%s %s  then %s  %s", tn, td, navShortName(nav.nextKind), rd);
      } else if (nav.kind == NAV_ARRIVE) snprintf(line, sizeof(line), "%s  left %s", tn, rd);
      else snprintf(line, sizeof(line), "%s %s  left %s", tn, td, rd);
      fitText(botBar, line, availW, out, sizeof(out));
      botBar.print(out);
    }
  } else if (page == 0 && !follow && isGlobe(vLevel)) {
    botBar.setTextColor(H_CYAN);
    printL("= zoom  F: me  pan ; . , /");
  } else if (page == 0 && !follow) {
    botBar.setTextColor(C_WARN);
    sprintf(s, "Ctr %.5f,%.5f Space:go", vLat, vLon);
    printL(s);
  } else if (motion.live() && homeValid) {
    float km = (float)gcKm(motion.lat(), motion.lon(), homeLat, homeLon);
    char d[20];
    fmtDist(km, d);
    botBar.setTextColor(C_HOME);
    if (km < 0.03f) sprintf(s, "You are home");
    else sprintf(s, "Home %s %s", d, dirName(motion.lat(), motion.lon(), homeLat, homeLon));
    printL(s);
  } else if (motion.live()) {
    botBar.setTextColor(C_TEXT);
    if (ukUnits) sprintf(s, "%.5f,%.5f  %.0fmph", motion.lat(), motion.lon(), motion.speedKmh() * 0.621371f);
    else sprintf(s, "%.5f,%.5f  %.0fkm/h", motion.lat(), motion.lon(), motion.speedKmh());
    printL(s);
  } else {
    botBar.setTextColor(C_DIM);
    printL(haveLast ? "Waiting for fix (last position)" : "Waiting for fix...  H: help");
  }
  botBar.drawFastVLine(availW + 3, 1, 7, H_LINE);
  static const uint16_t modeTone[] = {H_MINT, H_CYAN, H_ORANGE};
  botBar.setTextColor(modeTone[etaMode % 3]);
  botBar.setCursor(SCR_W - modeW - 2, 0);
  botBar.print(modeName);
  botBar.drawFastHLine(0, 0, SCR_W, H_LINE);
  pushBar(botBar, 0, TOP_H + MAP_H, lastBotHash, botBarValid);
}

static void openNearby() {
  double la, lo;
  if (!havePos(la, lo)) { la = vLat; lo = vLon; }
  sNearby = true; sQuery[0] = 0; sCount = 0; sSearched = false; sPending = false;
  sSel = 0; sTop = 0;
  searchRoute = true; searchReturnPage = PAGE_HOME; pickForWpt = false;
  page = PAGE_SEARCH;
  showToast("Finding places...");
  drawBars();
  uint32_t now = millis();
  bool hit = nearCacheLat < 1e8 && gcKm(nearCacheLat, nearCacheLon, la, lo) < 0.05 && (uint32_t)(now - nearCacheAt) < 180000u;
  if (hit) {
    memcpy(sRes, nearCache, sizeof(PlaceRec) * nearCacheN);
    sCount = nearCacheN;
  } else {
    sCount = placeSearch.nearby(la, lo, sRes, 20);
    memcpy(nearCache, sRes, sizeof(PlaceRec) * sCount);
    nearCacheN = sCount;
    nearCacheLat = la; nearCacheLon = lo; nearCacheAt = now;
  }
  sSearched = true;
  showToast(sCount ? "Near you" : "No places near you");
  dirty = true;
}
static void openGoTo() {
  // Garmin-style "Where to?" menu: search, coordinates, home, work, recents, saved.
  coordMode = 0; pickForWpt = false; searchRoute = false; sNearby = false;
  whereSel = 0; whereTop = 0;
  page = PAGE_COORD; dirty = true;
}
static int homeRowCount() { return 3; }
static const char *homeRowLabel(int i) {
  static const char *L[] = {"Explore", "Near me", "Go to"};
  return (i >= 0 && i < 3) ? L[i] : "";
}
static const char *homeRowKey(int i) {
  static const char *K[] = {"1", "2", "3"};
  return (i >= 0 && i < 3) ? K[i] : "";
}
static void openMapCard() {
  if (pinValid && geo::distM(pinLat, pinLon, vLat, vLon) < 25.0) {
    cardLat = pinLat; cardLon = pinLon;
    snprintf(cardName, sizeof(cardName), "%s", pinName[0] ? pinName : "Place");
  } else {
    cardLat = vLat; cardLon = vLon;
    snprintf(cardName, sizeof(cardName), "Map point");
  }
  mapCard = 1; mapCardSel = 0; dirty = true;
}
static void homeSelect(int i) {
  switch (i) {
    case 0:
      page = 0; dirMode = false;
      if (havePos(vLat, vLon)) follow = true;
      dirty = true; break;
    case 1: openNearby(); break;
    case 2: openGoTo(); break;
    default: break;
  }
}

static void drawHomeView() {
  view.fillSprite(H_BG);
  // Brand and GPS gauge on the top line.
  view.setFont(&fonts::FreeSansBold9pt7b);
  view.setTextColor(H_ACCENT);
  view.setCursor(10, 1);
  view.print("O-NAV");
  int brandW = view.textWidth("O-NAV");
  view.setFont(&fonts::Font0);
  bool alive = gnss.lastByteMs && millis() - gnss.lastByteMs < 3000;
  bool fix = motion.gpsFresh();
  int bars = 0;
  char st[28];
  if (!alive) { bars = 0; strcpy(st, "No GPS"); }
  else if (fix) {
    int used = gnss.fix.satsUsed;
    bars = used >= 8 ? 5 : (used >= 6 ? 4 : (used >= 4 ? 3 : 2));
    snprintf(st, sizeof(st), "FIX %d sats", used);
  } else {
    int tr = gnss.trackedCount();
    bars = tr >= 4 ? 3 : (tr >= 1 ? 2 : 1);
    snprintf(st, sizeof(st), "Searching %d/%d", tr, gnss.visibleCount());
  }
  uint16_t gc = fix ? H_OK : (alive ? H_WARN : C_BAD);
  int sy = 5;
  int gx = SCR_W - 10 - (view.textWidth(st) + 4) - 26;
  if (gx < 52) gx = 52;
  for (int i = 0; i < 5; i++) {
    int h = 2 + i * 2;
    uint16_t c = i < bars ? gc : H_LINE;
    view.fillRect(gx + i * 5, sy + 12 - h, 3, h, c);
  }
  view.setTextColor(gc);
  view.setCursor(SCR_W - view.textWidth(st) - 10, sy);
  view.print(st);

  // Compact clock and battery between the brand and the GPS status.
  char hb[24] = "";
  char clk[12];
  if (localTimeStr(clk, false)) snprintf(hb, sizeof(hb), "%s", clk);
  int bat = M5Cardputer.Power.getBatteryLevel();
  if (bat >= 0 && bat <= 100) {
    size_t l = strlen(hb);
    snprintf(hb + l, sizeof(hb) - l, "%s%d%%", l ? "  " : "", bat);
  }
  if (hb[0]) {
    int leftX = 10 + brandW + 10;
    int rightX = gx - 8;
    int need = view.textWidth(hb);
    if (leftX + need <= rightX) {
      view.setTextColor(fix ? H_TEXT : H_DIM);
      view.setCursor(leftX, sy);
      view.print(hb);
    } else if (clk[0] && leftX + view.textWidth(clk) <= rightX) {
      view.setTextColor(fix ? H_TEXT : H_DIM);
      view.setCursor(leftX, sy);
      view.print(clk);
    }
  }

  // Three compact rounded cards. One bright choice, clear key chips.
  int n = homeRowCount();
  if (homeSel >= n) homeSel = n - 1;
  if (homeSel < 0) homeSel = 0;
  const int x0 = 10, cw = SCR_W - 20, ch = 22, gap = 2, y0 = 22;
  static const uint16_t rowTone[] = {H_CYAN, H_MINT, H_ORANGE, H_VIOLET};
  for (int r = 0; r < n; r++) {
    int y = y0 + r * (ch + gap);
    bool sel = r == homeSel;
    uint16_t tone = rowTone[r % 4];
    if (sel) {
      view.fillSmoothRoundRect(x0, y, cw, ch, 10, H_ACCENT);
      view.fillSmoothRoundRect(x0 + cw - 32, y + 3, 22, 16, 6, H_BG);
      view.setTextColor(H_ACCENT);
    } else {
      view.fillSmoothRoundRect(x0, y, cw, ch, 10, H_PANEL);
      view.drawRoundRect(x0, y, cw, ch, 10, H_LINE);
      view.fillSmoothRoundRect(x0 + 4, y + 4, 3, ch - 8, 1, tone);
      view.fillSmoothRoundRect(x0 + cw - 32, y + 3, 22, 16, 6, H_PANEL2);
      view.setTextColor(tone);
    }
    view.setFont(&fonts::Font0);
    view.setCursor(x0 + cw - 26, y + 7);
    view.print(homeRowKey(r));
    view.setFont(&fonts::FreeSansBold9pt7b);
    view.setTextColor(sel ? H_BG : H_TEXT);
    view.setCursor(x0 + 16, y + 3);
    view.print(homeRowLabel(r));
    if (sel) {
      int cx = x0 + 14 + view.textWidth(homeRowLabel(r)) + 8;
      view.fillTriangle(cx, y + 7, cx, y + 16, cx + 6, y + 12, H_BG);
    }
  }
  view.setFont(&fonts::Font0);
  if (millis() < toastUntil) {
    view.setTextColor(H_ACCENT);
    char t[48];
    fitText(view, toast, SCR_W - 20, t, sizeof(t));
    view.setCursor((SCR_W - view.textWidth(t)) / 2, 99);
    view.print(t);
  } else {
    const char *hint = "Enter: open   ; . pick   Del: map";
    view.setTextColor(H_SUBTLE);
    view.setCursor((SCR_W - view.textWidth(hint)) / 2, 99);
    view.print(hint);
  }
}

static void drawSavedView() {
  view.fillSprite(H_BG);
  drawHeader("Saved & Recent");
  int n = buildQuickDests(quickBuf, 40);
  if (!n) {
    view.setFont(&fonts::Font0);
    view.setTextColor(H_TEXT);
    view.setCursor(8, 32); view.print("No saved places yet.");
    view.setTextColor(H_DIM);
    view.setCursor(8, 48); view.print("Set home with J J on the map.");
    view.setCursor(8, 64); view.print("Save a place from the map menu.");
    view.setCursor(8, 96); view.print("Del: back");
    return;
  }
  const int ROWS = 6, RH = 14, Y0 = 20;
  if (savedPageSel >= n) savedPageSel = n - 1;
  if (savedPageSel < savedPageTop) savedPageTop = savedPageSel;
  if (savedPageSel >= savedPageTop + ROWS) savedPageTop = savedPageSel - ROWS + 1;
  if (savedPageTop > n - ROWS) savedPageTop = n - ROWS > 0 ? n - ROWS : 0;
  int pins = (homeValid ? 1 : 0) + (workValid ? 1 : 0);
  int recEnd = pins + (int)recents.size();
  int shown = n < ROWS ? n : ROWS;
  view.setFont(&fonts::Font0);
  view.fillSmoothRoundRect(6, Y0 - 1, SCR_W - 12, shown * RH + 2, 10, H_PANEL);
  for (int r = 0; r < shown; r++) {
    int idx = savedPageTop + r, y = Y0 + r * RH;
    bool sel = idx == savedPageSel;
    if (sel) {
      view.fillSmoothRoundRect(9, y, SCR_W - 18, RH - 1, 6, H_PANEL2);
      view.fillSmoothRoundRect(11, y + 3, 3, RH - 7, 1, H_ACCENT);
    } else if (r < shown - 1) view.fillRect(16, y + RH - 1, SCR_W - 32, 1, H_LINE);
    char nm[32], tag[8];
    strncpy(nm, quickBuf[idx].name, 31); nm[31] = 0;
    strcpy(tag, idx < pins ? "PIN" : (idx < recEnd ? "REC" : "SAV"));
    int tw = view.textWidth(tag);
    view.setTextColor(H_TEXT);
    view.setCursor(16, y + 3);
    view.print(nm);
    uint16_t tc = idx < pins ? H_ORANGE : (idx < recEnd ? H_BLUE : H_MINT);
    view.setTextColor(sel ? H_ACCENT : tc);
    view.setCursor(SCR_W - 14 - tw, y + 3);
    view.print(tag);
  }
  if (n > ROWS) {
    int h = (MAP_H - Y0) * ROWS / n;
    int y = Y0 + (MAP_H - Y0 - h) * savedPageTop / (n - ROWS);
    view.fillRect(SCR_W - 5, y, 2, h, H_DIM);
  }
}

static void drawMapCard() {
  // Rounded action card shown over the map after Enter.
  const int px = 28, py = 12, pw = SCR_W - 56, ph = 80;
  view.fillSmoothRoundRect(px, py, pw, ph, 11, H_BG);
  view.drawRoundRect(px, py, pw, ph, 11, H_LINE);
  view.drawRoundRect(px + 1, py + 1, pw - 2, ph - 2, 10, H_LINE);
  char title[48];
  view.setFont(&fonts::FreeSansBold9pt7b);
  fitText(view, cardName, pw - 18, title, sizeof(title));
  view.setTextColor(H_ACCENT);
  view.setCursor(px + 9, py + 3);
  view.print(title);
  view.setFont(&fonts::Font0);
  const char *opts[] = {"Route here", "Sync point"};
  for (int r = 0; r < 2; r++) {
    int y = py + 22 + r * 20;
    bool sel = r == mapCardSel;
    if (sel) {
      view.fillSmoothRoundRect(px + 6, y, pw - 12, 17, 6, H_ACCENT);
      view.setTextColor(H_BG);
    } else {
      view.fillSmoothRoundRect(px + 6, y, pw - 12, 17, 6, H_PANEL);
      view.setTextColor(H_TEXT);
    }
    view.setCursor(px + 12, y + 5);
    view.print(opts[r]);
    if (sel) { view.setCursor(px + pw - 18, y + 5); view.print(">"); }
  }
  view.setTextColor(H_DIM);
  view.setCursor(px + 9, py + ph - 10);
  view.print("; . pick   Enter go   Del close");
}

static void renderView() {
  if (page == 0) {
    if (dirMode) drawDirView();
    else if (isGlobe(vLevel)) drawAtlasView(); else drawMapView();
    if (mapCard && !dirMode) drawMapCard();
  } else if (page == 1) drawSettingsView();
  else if (page == 2) drawInfoView();
  else if (page == PAGE_SEARCH) drawSearchView();
  else if (page == PAGE_COORD) drawCoordView();
  else if (page == PAGE_HOME) drawHomeView();
  else if (page == PAGE_SAVED) drawSavedView();
  else drawHelpView();
  view.pushSprite(0, TOP_H);
  lastViewDraw = millis();
  dirty = false;
}



static uint16_t PREVIEW_FILL = 0;
static void setPreviewFill() {
  uint16_t c = darkNow ? 0x2124 : 0xD69A;
  PREVIEW_FILL = (c >> 8) | (c << 8);
}

static void previewPan(int dx, int dy) {
  uint16_t *b = (uint16_t *)view.getBuffer();
  const int W = SCR_W, H = MAP_H;
  if (abs(dx) >= W || abs(dy) >= H) { view.fillSprite(PREVIEW_FILL); return; }

  int sx = dx, sy = dy;
  if (sy >= 0) {
    for (int y = 0; y < H; y++) {
      int oy = y + sy;
      uint16_t *dst = b + y * W;
      if (oy >= H) { for (int x = 0; x < W; x++) dst[x] = PREVIEW_FILL; continue; }
      uint16_t *src = b + oy * W;
      if (sx >= 0) { memmove(dst, src + sx, (W - sx) * 2); for (int x = W - sx; x < W; x++) dst[x] = PREVIEW_FILL; }
      else { memmove(dst - sx, src, (W + sx) * 2); for (int x = 0; x < -sx; x++) dst[x] = PREVIEW_FILL; }
    }
  } else {
    for (int y = H - 1; y >= 0; y--) {
      int oy = y + sy;
      uint16_t *dst = b + y * W;
      if (oy < 0) { for (int x = 0; x < W; x++) dst[x] = PREVIEW_FILL; continue; }
      uint16_t *src = b + oy * W;
      if (sx >= 0) { memmove(dst, src + sx, (W - sx) * 2); for (int x = W - sx; x < W; x++) dst[x] = PREVIEW_FILL; }
      else { memmove(dst - sx, src, (W + sx) * 2); for (int x = 0; x < -sx; x++) dst[x] = PREVIEW_FILL; }
    }
  }
}


static void previewZoom(bool in) {
  uint16_t *b = (uint16_t *)view.getBuffer();
  const int W = SCR_W, H = MAP_H, cx = W / 2, cy = H / 2;
  if (in) {

    auto row = [&](int y) {
      int syy = cy + (y - cy) / 2;
      uint16_t *dst = b + y * W, *src = b + syy * W;
      for (int x = 0; x < cx; x++) dst[x] = src[cx + (x - cx) / 2];
      for (int x = W - 1; x >= cx; x--) dst[x] = src[cx + (x - cx) / 2];
    };
    for (int y = 0; y < cy; y++) row(y);
    for (int y = H - 1; y > cy; y--) row(y);
    row(cy);
  } else {

    for (int i = 0; i <= cy; i++) {
      for (int side = 0; side < 2; side++) {
        int y = side == 0 ? cy - i : cy + i;
        if (y < 0 || y >= H || (side == 1 && i == 0)) continue;
        int syy = cy + (y - cy) * 2;
        uint16_t *dst = b + y * W;
        if (syy < 0 || syy >= H) { for (int x = 0; x < W; x++) dst[x] = PREVIEW_FILL; continue; }
        uint16_t *src = b + syy * W;
        for (int x = cx; x < W; x++) { int sx2 = cx + (x - cx) * 2; dst[x] = sx2 < W ? src[sx2] : PREVIEW_FILL; }
        for (int x = cx - 1; x >= 0; x--) { int sx2 = cx + (x - cx) * 2; dst[x] = sx2 >= 0 ? src[sx2] : PREVIEW_FILL; }
      }
    }
  }
}

static void showPreview() {
  view.pushSprite(0, TOP_H);
  deferUntil = millis() + SETTLE_MS;
  dirty = true;
}

static void panBy(int dxPix, int dyPix) {
  follow = false;
  if (isGlobe(vLevel)) {
    int32_t lr = atlasLonRange(vLevel), tr = atlasLatRange(vLevel);
    if (tr >= 18000) dyPix = 0;  // world view: no vertical pan
    vLon = geo::wrapLon(vLon + (double)dxPix * lr / 100.0 / SCR_W);
    vLat = atlasDisplayLat() - (double)dyPix * tr / 100.0 / MAP_H;
    double maxLat = 90.0 - (tr / 200.0);
    if (maxLat < 0) maxLat = 0;
    if (vLat > maxLat) vLat = maxLat;
    if (vLat < -maxLat) vLat = -maxLat;
    clampAtlasCenter();
    if (page == 0) { setPreviewFill(); previewPan(dxPix, dyPix); showPreview(); return; }
  } else {
    int z = mapZ(vLevel);
    double dl, dn, wx, wy;
    toDisp(vLat, vLon, z, dl, dn);
    double offLat = dl - vLat, offLon = dn - vLon;
    geo::latLonToWorld(dl, dn, z, wx, wy);
    double nl, nn;
    geo::worldToLatLon(wx + dxPix, wy + dyPix, z, nl, nn);
    vLat = nl - offLat;
    vLon = geo::wrapLon(nn - offLon);
    if (vLat > 85) vLat = 85;
    if (vLat < -85) vLat = -85;
    if (page == 0) { setPreviewFill(); previewPan(dxPix, dyPix); showPreview(); return; }
  }
  dirty = true;
}

static void centreOnMyLocation() {
  double a, b;
  if (!havePos(a, b)) return;
  vLat = a; vLon = b;
  follow = true;
  if (isGlobe(vLevel)) clampAtlasCenter();
}

static void setLevel(int lv) {
  if (lv < 0) lv = 0;
  if (lv > MAX_LEVEL) lv = MAX_LEVEL;
  if (lv == vLevel) return;
  int oldLv = vLevel;
  bool oldAtlas = isGlobe(oldLv);
  vLevel = lv;
  if (isGlobe(vLevel)) clampAtlasCenter();
  bool bothMap = page == 0 && !isGlobe(lv) && !oldAtlas && abs(lv - oldLv) == 1;
  bool in = lv > oldLv;
  if (bothMap) { setPreviewFill(); previewZoom(in); showPreview(); }
  else dirty = true;
}

// Say the current instruction now. Used when R opens guidance. It works
// even without a fresh GPS fix, from the route start, as the guide screen did.
static void voicePromptNow() {
  if (!voiceOn || activeRoute.size() < 2) return;
  bool live = motion.live();
  double la = live ? motion.lat() : activeRoute[0].lat;
  double lo = live ? motion.lon() : activeRoute[0].lon;
  NavResult vn = computeNav(la, lo, live);
  voiceTick(vn);
  voiceEtaTick(vn);
  if (voiceErr[0]) { showToast(voiceErr); voiceErr[0] = 0; }
}

static void playRerouteVoice() {
  if (!voiceOn) return;
  if (!voiceHasClip("a_rerouting")) return;
  // Flush a stale prompt at once, then say "Rerouting" and wait for the whole
  // clip to play. Routing starts only after this returns, so SD work cannot
  // cut the voice off.
  if (M5Cardputer.Speaker.isPlaying()) M5Cardputer.Speaker.stop();
  if (!voicePlay("a_rerouting", nullptr)) return;
  voiceLastMs = millis();
  uint32_t t0 = millis();
  while (M5Cardputer.Speaker.isPlaying() && millis() - t0 < 2500) { gnss.poll(); delay(10); }
  delay(70);
  if (!M5Cardputer.Speaker.isPlaying() && voiceBuf) { free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0; }
}

// Instant feedback before a blocking job (routing reads the SD card for a
// few seconds). The user always sees that the choice was accepted.
static void showBusy(const char *title, const char *sub) {
  view.fillSprite(H_BG);
  const int px = 30, py = 22, pw = SCR_W - 60, ph = 64;
  view.fillSmoothRoundRect(px, py, pw, ph, 12, H_PANEL);
  view.drawRoundRect(px, py, pw, ph, 12, H_LINE);
  view.setFont(&fonts::FreeSansBold9pt7b);
  char t[40];
  fitText(view, title, pw - 18, t, sizeof(t));
  view.setTextColor(H_ACCENT);
  view.setCursor((SCR_W - view.textWidth(t)) / 2, py + 10);
  view.print(t);
  char line[48];
  view.setFont(&fonts::Font0);
  fitText(view, sub ? sub : "", pw - 22, line, sizeof(line));
  view.setTextColor(H_CYAN);
  view.setCursor((SCR_W - view.textWidth(line)) / 2, py + 29);
  view.print(line);
  const char *hint = "Please wait...";
  view.setTextColor(H_DIM);
  view.setCursor((SCR_W - view.textWidth(hint)) / 2, py + 46);
  view.print(hint);
  view.pushSprite(0, TOP_H);
  lastViewDraw = millis();
  dirty = false;
}

static void startRouteTo(double lat, double lon, const char *name, bool sayReroute) {
  (void)sayReroute;  // a new destination is "Routing"; only a live route is "Rerouting"
  // Rerouting means replacing a route that is already active. A fresh
  // destination, or one chosen after arrival, is just Routing.
  bool reroute = activeRoute.size() >= 2;
  mapCard = 0;
  if (!screenOff) {
    showToast(reroute ? "Rerouting..." : "Routing...");
    drawBars();
    showBusy(reroute ? "Rerouting" : "Routing", name);
  }
  if (reroute) playRerouteVoice();  // full clip first, then the routing work
  addRecent(lat, lon, name);
  waypoints.clear();
  Waypoint w = {lat, lon, ""};
  snprintf(w.name, sizeof(w.name), "%s", name);
  waypoints.push_back(w); wptSel = 0; saveWpts();
  voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0; voiceAlmost = false; voiceKick = true;
  resetTrip();
  calcRoute(); setReplanFromLen();
  vLat = lat; vLon = lon;
  if (vLevel < 15) vLevel = 16;
  follow = false; page = 0; dirMode = true; dirty = true;
  showToast(activeRouteIsStreet ? "Route ready!" : routeFailReason);
}

static void whereActivate(int idx) {
  int n = buildWhereList();
  if (idx < 0 || idx >= n) return;
  uint8_t kind = whereBuf.item[idx].kind;
  if (kind == 0) {
    showToast("Find a place");
    searchRoute = true; searchReturnPage = PAGE_COORD; pickForWpt = false; sNearby = false;
    sQuery[0] = 0; sCount = 0; sSearched = false; sPending = false; sSel = 0; sTop = 0;
    page = PAGE_SEARCH; dirty = true;
  } else if (kind == 1) {
    showToast("Enter coordinates");
    coordLatStr[0] = 0; coordLonStr[0] = 0; coordField = 0; coordMode = 1; coordForRoute = true;
    dirty = true;
  } else {
    startRouteTo(whereBuf.item[idx].lat, whereBuf.item[idx].lon, whereBuf.item[idx].label, false);
  }
}

static void goShortcut(int n) {
  if (n <= 0) return;
  if (n == 1) {
    if (!homeValid) { showToast("No home yet: press J twice"); return; }
    startRouteTo(homeLat, homeLon, "Home", true);
  } else if (n == 2) {
    if (!workValid) { showToast("No work yet: press K twice"); return; }
    startRouteTo(workLat, workLon, "Work", true);
  } else {
    int i = n - 3;
    if (i >= (int)savedLocs.size()) { showToast("No such saved preset"); return; }
    startRouteTo(savedLocs[i].lat, savedLocs[i].lon, savedLocs[i].name, true);
  }
}

static void handleKeys() {
  M5Cardputer.update();
  auto &kb = M5Cardputer.Keyboard;
  static uint32_t pressT = 0, lastRep = 0;
  static uint32_t goLastMs = 0;
  static int goCount = 0;
  static std::vector<Point2D_t> prevKeys, newKeys;
  bool changed = kb.isChange();
  uint32_t now = millis();
  // Btn Go (BtnA): 1 press = Home, 2 = Work, 3 = preset 1, 4 = preset 2 ...
  // Works with the screen off too, so the device can stay in a pocket and
  // start voice guidance without waking the display. Keyboard keys wake it.
  if (M5Cardputer.BtnA.wasPressed()) {
    lastKeyMs = now;
    if (peekActive) { peekActive = false; M5Cardputer.Display.setBrightness(BRIGHT[brightIdx]); }
    goCount++; goLastMs = now;
  }
  if (goCount && now - goLastMs > 650 && !M5Cardputer.BtnA.isPressed()) {
    int n = goCount; goCount = 0;
    goShortcut(n);
    return;
  }
  if (!kb.isPressed()) { swallowKey = false; prevKeys.clear(); return; }
  lastKeyMs = now;
  if (peekActive) { peekActive = false; M5Cardputer.Display.setBrightness(BRIGHT[brightIdx]); }
  if (screenOff) {
    screenOff = false;
    swallowKey = true;
    prevKeys.clear();
    M5Cardputer.Display.wakeup();
    M5Cardputer.Display.setBrightness(BRIGHT[brightIdx]);
    dirty = true;
    lastBarDraw = 0;
    return;
  }
  if (swallowKey) return;
  // Find only keys that went down in this update. A release event must not
  // type a still-held key again, and holding one key while pressing another
  // must not repeat the first key.
  newKeys.clear();
  if (changed) {
    for (const auto &kp : kb.keyList()) {
      bool was = false;
      for (const auto &q : prevKeys) if (q.x == kp.x && q.y == kp.y) { was = true; break; }
      if (!was) newKeys.push_back(kp);
    }
  }
  prevKeys = kb.keyList();
  bool repeat = false;
  if (changed) {
    if (newKeys.empty()) return;  // release only
    pressT = now; lastRep = now;
  }
  else if (now - pressT > 350 && now - lastRep > 110) { repeat = true; lastRep = now; }
  else return;

  auto st = kb.keysState();
  // Global menu shortcuts: 1 Explore, 2 Near me, 3 Go to, 4 Saved,
  // 5 Settings, 6 Info. Digits still type normally in input boxes.
  if (!repeat && !(page == PAGE_SEARCH || (page == PAGE_COORD && (coordMode == 1 || (coordMode == 2 && savedRenaming))) || (page == 0 && mapCard))) {
    for (char c : st.word) {
      if (c >= '1' && c <= '6') {
        if (c <= '3') {
          homeSel = c - '1';
          homeSelect(homeSel);
        } else if (c == '4') {
          mapCard = 0; page = PAGE_SAVED; savedPageSel = 0; savedPageTop = 0; dirty = true;
        } else if (c == '5') {
          mapCard = 0; page = 1; dirty = true;
        } else {
          mapCard = 0; page = 2; dirty = true;
        }
        return;
      }
    }
  }
  bool aUp = false, aDown = false, aLeft = false, aRight = false;
  for (uint8_t hk : st.hid_keys) {
    if (hk == 0x52) aUp = true;
    else if (hk == 0x51) aDown = true;
    else if (hk == 0x50) aLeft = true;
    else if (hk == 0x4F) aRight = true;
  }
  if (!repeat) {
    st.word.clear();
    for (const auto &kp : newKeys) {
      char c = (char)kb.getKey(kp);
      if ((unsigned char)c >= 32 && (unsigned char)c < 127) st.word.push_back(c);
    }
  }
  if (page == PAGE_COORD) {
    if (coordMode == 1) {
      char *cur = (coordField == 0) ? coordLatStr : coordLonStr;
      if (st.del) { int n = strlen(cur); if (n > 0) cur[n - 1] = 0; else if (coordField == 1) coordField = 0; else if (!repeat) { coordMode = 0; coordForRoute = false; page = PAGE_COORD; dirty = true; } dirty = true; return; }
      if (st.tab) { coordMode = 0; coordForRoute = false; page = PAGE_COORD; dirty = true; return; }
      if (st.enter && !repeat) {
        if (coordField == 0) { if (strlen(coordLatStr) > 0) coordField = 1; }
        else {
          double a = 0, b = 0;
          if (sscanf(coordLatStr, "%lf", &a) == 1 && sscanf(coordLonStr, "%lf", &b) == 1 && fabs(a) <= 90 && fabs(b) <= 180) {
            char nm[24]; snprintf(nm, sizeof(nm), "%.5f,%.5f", a, b);
            coordMode = 0;
            if (coordForRoute) { coordForRoute = false; startRouteTo(a, b, nm, false); }
            else { Waypoint w = {a, b, ""}; snprintf(w.name, 32, "Stop %d", (int)waypoints.size() + 1); waypoints.push_back(w); wptSel = (int)waypoints.size() - 1; saveWpts(); showToast("Waypoint added"); }
          } else showToast("Invalid coordinates");
        }
        dirty = true; return;
      }
      if (!repeat) for (char ch : st.word) if (isdigit((unsigned char)ch) || ch == '-' || ch == '.') { int n = strlen(cur); if (n < 20) { cur[n] = ch; cur[n + 1] = 0; } }
      dirty = true; return;
    }
    if (coordMode == 2) {
      if (savedRenaming) {
        if (st.enter && !repeat) {
          if (!savedLocs.empty()) {
            const char *src = savedRenameBuf;
            while (*src == ' ') src++;
            size_t len = strlen(src);
            while (len > 0 && src[len - 1] == ' ') len--;
            if (len > 31) len = 31;
            memcpy(savedLocs[savedSel].name, src, len);
            savedLocs[savedSel].name[len] = 0;
            if (!savedLocs[savedSel].name[0]) snprintf(savedLocs[savedSel].name, sizeof(savedLocs[savedSel].name), "Saved %d", savedSel + 1);
            saveWpts();
          }
          savedRenaming = false; dirty = true; return;
        }
        if (st.del) {
          int n = strlen(savedRenameBuf); if (n > 0) savedRenameBuf[n - 1] = 0;
          dirty = true; return;
        }
        for (char ch : st.word) if (!repeat && isprint((unsigned char)ch)) {
          int n = strlen(savedRenameBuf);
          if (n < (int)sizeof(savedRenameBuf) - 1) { savedRenameBuf[n] = ch; savedRenameBuf[n + 1] = 0; }
        }
        dirty = true; return;
      }
      if (st.tab) { coordMode = 0; dirty = true; return; }
      if (st.del && !repeat && !savedLocs.empty()) { savedLocs.erase(savedLocs.begin() + savedSel); if (savedSel >= (int)savedLocs.size()) savedSel = max(0, (int)savedLocs.size() - 1); saveWpts(); dirty = true; return; }
      if (st.enter && !repeat && !savedLocs.empty()) { waypoints.push_back(savedLocs[savedSel]); wptSel = (int)waypoints.size() - 1; saveWpts(); coordMode = 0; showToast("Added saved loc"); dirty = true; return; }
      for (char ch : st.word) {
        if (ch == ';' && savedSel > 0) savedSel--;
        else if (ch == '.' && savedSel < (int)savedLocs.size() - 1) savedSel++;
        else if ((ch == 'r' || ch == 'R') && !savedLocs.empty() && !repeat) {
          savedRenaming = true;
          strncpy(savedRenameBuf, savedLocs[savedSel].name, sizeof(savedRenameBuf) - 1);
          savedRenameBuf[sizeof(savedRenameBuf) - 1] = 0;
        }
      }
      dirty = true; return;
    }
    // Where to? list: pick a row and go. One Enter starts the route.
    // Del removes a Recent or Saved row; on any other row it goes back.
    if (st.tab && !repeat) { page = PAGE_HOME; dirty = true; return; }
    int n = buildWhereList();
    if (whereSel >= n) whereSel = n - 1;
    if (whereSel < 0) whereSel = 0;
    if (st.del && !repeat) {
      const WhereItem &it = whereBuf.item[whereSel];
      if (it.src == 1 && it.idx < recents.size()) {
        recents.erase(recents.begin() + it.idx);
        saveRecents();
        showToast("Recent deleted");
      } else if (it.src == 2 && it.idx < savedLocs.size()) {
        savedLocs.erase(savedLocs.begin() + it.idx);
        saveWpts();
        showToast("Saved place deleted");
      } else {
        page = PAGE_HOME; dirty = true; return;
      }
      int nn = buildWhereList();
      if (whereSel >= nn) whereSel = nn - 1;
      if (whereSel < 0) whereSel = 0;
      dirty = true; return;
    }
    if (st.enter && !repeat) { whereActivate(whereSel); return; }
    if (aUp || aLeft) { if (whereSel > 0) whereSel--; }
    else if (aDown) { if (whereSel < n - 1) whereSel++; }
    else if (aRight && !repeat) { whereActivate(whereSel); return; }
    for (char ch : st.word) {
      if (ch == ';' || ch == ',') { if (whereSel > 0) whereSel--; }
      else if (ch == '.') { if (whereSel < n - 1) whereSel++; }
      else if ((ch == 's' || ch == 'S') && !repeat) { whereActivate(0); return; }
      else if ((ch == 'n' || ch == 'N') && !repeat) { whereActivate(1); return; }
      else if ((ch == 'd' || ch == 'D') && !repeat) { whereActivate(whereSel); return; }
    }
    dirty = true; return;
  }
  if (page == PAGE_SEARCH) {
    if (st.del) {
      int n = strlen(sQuery);
      if (n) { sQuery[n - 1] = 0; sPending = n > 1; sSearched = false; sCount = 0; sTypedMs = now; }
      else if (!repeat) { page = searchReturnPage; searchRoute = false; sNearby = false; searchReturnPage = 0; }
      dirty = true;
      return;
    }
    if (repeat) {
      for (char c : st.word) {
        if (c == ';' && sSel > 0) sSel--;
        if (c == '.' && sSel < sCount - 1) sSel++;
      }
      dirty = true;
      return;
    }
    if (st.tab) { page = searchReturnPage; searchRoute = false; sNearby = false; searchReturnPage = 0; dirty = true; return; }
    if (aUp || aLeft) { if (sSel > 0) sSel--; dirty = true; return; }
    if (aDown) { if (sSel < sCount - 1) sSel++; dirty = true; return; }
    if (aRight && !repeat && sCount && !sPending) { st.enter = true; }
    if (st.enter) {
      if (sPending) runSearch();
      if (sCount && pickForWpt) {
        const PlaceRec &pr = sRes[sSel]; Waypoint w = {pr.lat, pr.lon, ""};
        strncpy(w.name, nameOf(pr), 31); w.name[31] = 0;
        waypoints.push_back(w); wptSel = (int)waypoints.size() - 1;
        saveWpts(); pickForWpt = false; page = PAGE_COORD; showToast("Landmark added!");
      } else if (sCount && searchRoute) {
        const PlaceRec &pr = sRes[sSel]; char nm[32];
        strncpy(nm, nameOf(pr), 31); nm[31] = 0;
        searchRoute = false;
        startRouteTo(pr.lat, pr.lon, nm, false);
      } else if (sCount) {
        // Choosing a place starts guidance at once (no extra key press).
        const PlaceRec &pr = sRes[sSel]; char nm[32];
        strncpy(nm, nameOf(pr), 31); nm[31] = 0;
        gotoResult(pr);
        startRouteTo(pr.lat, pr.lon, nm, false);
      }
      dirty = true; return;
    }
    if (aUp || aLeft) { if (sSel > 0) sSel--; }
    else if (aDown) { if (sSel < sCount - 1) sSel++; }
    else if (aRight && !repeat && sCount) { st.enter = true; }
    for (char c : st.word) {
      if (c == ';' || c == ',') { if (sSel > 0) sSel--; }
      else if (c == '.') { if (sSel < sCount - 1) sSel++; }
      else if (c == '/' && !repeat && sCount) { st.enter = true; }
      else if ((c == 'w' || c == 'W') && sCount > 0 && (sQuery[0] || sNearby)) {
        const PlaceRec &pr = sRes[sSel];
        Waypoint w = {pr.lat, pr.lon, ""};
        strncpy(w.name, nameOf(pr), 31); w.name[31] = 0;
        waypoints.push_back(w); wptSel = (int)waypoints.size() - 1;
        saveWpts(); showToast("Added landmark stop!");
        dirty = true; return;
      }
      else if (c == '=' && searchRoute && !repeat) {
        coordLatStr[0] = 0; coordLonStr[0] = 0; coordField = 0; coordMode = 1; coordForRoute = true;
        page = PAGE_COORD; dirty = true; return;
      }
      else if (c == '`') { page = 0; }
      else if (isalnum((unsigned char)c) || c == ' ' || c == '-' || c == '\'') {
        if (sNearby) { sNearby = false; sQuery[0] = 0; sCount = 0; }
        int n = strlen(sQuery);
        if (n < (int)sizeof(sQuery) - 1) { sQuery[n] = c; sQuery[n + 1] = 0; }
        sPending = true; sSearched = false; sTypedMs = now;
      }
    }
    dirty = true;
    return;
  }
  if (page == PAGE_HOME) {
    int n = homeRowCount();
    if (st.del) { page = 0; dirty = true; return; }
    if (st.enter && !repeat) { homeSelect(homeSel); return; }
    bool moved = false;
    for (char c : st.word) {
      if (c == ';' || c == ',' || c == 'w' || c == 'W' || c == 'a' || c == 'A') { if (homeSel > 0) { homeSel--; moved = true; } }
      else if (c == '.' || c == 's' || c == 'S') { if (homeSel < n - 1) { homeSel++; moved = true; } }
      else if ((c == '/' || c == 'd' || c == 'D') && !repeat) { homeSelect(homeSel); return; }
      else if ((c == 'r' || c == 'R') && !repeat && !activeRoute.empty()) {
        page = 0; dirMode = true; dirty = true;
        voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0; voiceAlmost = false; voiceKick = true;
        if (voiceOn && !voiceHaveClips()) showToast("No voice: /map/voice.pak");
        voicePromptNow();
        return;
      }
    }
    if (!moved) {
      if (aUp || aLeft) { if (homeSel > 0) homeSel--; }
      else if (aDown) { if (homeSel < n - 1) homeSel++; }
      else if (aRight && !repeat) { homeSelect(homeSel); return; }
    }
    dirty = true; return;
  }
  if (page == PAGE_SAVED) {
    int n = buildQuickDests(quickBuf, 40);
    if (st.tab || st.del) { page = PAGE_HOME; dirty = true; return; }
    if ((st.enter || (aRight && !repeat)) && n > 0) {
      if (savedPageSel >= n) savedPageSel = n - 1;
      startRouteTo(quickBuf[savedPageSel].lat, quickBuf[savedPageSel].lon, quickBuf[savedPageSel].name, false);
      return;
    }
    if (aUp || aLeft) { if (savedPageSel > 0) savedPageSel--; }
    else if (aDown) { if (savedPageSel < n - 1) savedPageSel++; }
    for (char c : st.word) {
      if (c == ';' || c == ',' || c == 'w' || c == 'W') { if (savedPageSel > 0) savedPageSel--; }
      else if (c == '.' || c == 's' || c == 'S') { if (savedPageSel < n - 1) savedPageSel++; }
      else if (c == '/' && !repeat && n > 0) {
        if (savedPageSel >= n) savedPageSel = n - 1;
        startRouteTo(quickBuf[savedPageSel].lat, quickBuf[savedPageSel].lon, quickBuf[savedPageSel].name, false);
        return;
      }
    }
    dirty = true; return;
  }
  if (!repeat && st.del && homeArmMs && millis() - homeArmMs < 3000) {
    homeArmMs = 0;
    if (homeValid) {
      homeValid = false;
      if (sdOk) SD.remove("/map/home.txt");
      showToast("Home deleted");
      dirty = true;
    }
    return;
  }
  if (!repeat && st.del && workArmMs && millis() - workArmMs < 3000) {
    workArmMs = 0;
    if (workValid) {
      workValid = false;
      if (sdOk) SD.remove("/map/work.txt");
      showToast("Work deleted");
      dirty = true;
    }
    return;
  }
  if (!repeat && st.del && (page == 0 || page == 1 || page == 2 || page == 3)) {
    page = PAGE_HOME; dirty = true; return;
  }
  if (page == 0 && mapCard && !dirMode) {
    // Action card over the map: choose what Enter does at this place.
    if ((st.del || st.tab) && !repeat) { mapCard = 0; dirty = true; return; }
    bool go = false;
    for (char c : st.word) {
      if (c == ';' || c == ',' || c == 'w' || c == 'W') { if (mapCardSel > 0) mapCardSel--; }
      else if (c == '.' || c == 's' || c == 'S') { if (mapCardSel < 1) mapCardSel++; }
      else if ((c == '/' || c == 'd' || c == 'D') && !repeat) go = true;
    }
    if (aUp || aLeft) { if (mapCardSel > 0) mapCardSel--; }
    else if (aDown) { if (mapCardSel < 1) mapCardSel++; }
    else if (aRight && !repeat) go = true;
    if (st.enter && !repeat) go = true;
    if (go) {
      if (mapCardSel == 0) {
        char nm[48];
        snprintf(nm, sizeof(nm), "%s", cardName);
        mapCard = 0;
        startRouteTo(cardLat, cardLon, nm, false);
      } else {
        // Mark this place for O-NAV Sync (download tiles/places/roads here).
        mapCard = 0;
        vLat = cardLat; vLon = cardLon; follow = false;
        saveSyncPoint();
        dirty = true;
      }
    } else dirty = true;
    return;
  }
  if (!repeat && st.space && page == 0 && !dirMode && !isGlobe(vLevel)) {
    // Quick route to the map crosshair (pan map first with ; . , /).
    double la, lo;
    if (follow) {
      showToast("Pan map first, then Space");
      dirty = true;
      return;
    }
    if (!motion.live() && !havePos(la, lo)) {
      showToast("No GPS fix");
      dirty = true;
      return;
    }
    startRouteTo(vLat, vLon, "Map point", false);
    return;
  }
  if (!repeat) {
    if (st.enter) {
      if (page == 0 && !dirMode) {
        if (follow && motion.live()) { showToast("Pan map to a place, then Enter"); dirty = true; return; }
        openMapCard();
        return;
      }
      follow = true;
      dirMode = false;
      page = 0;
      double a, b;
      if (havePos(a, b)) { vLat = a; vLon = b; }
      if (isGlobe(vLevel) && motion.live()) vLevel = 14;
      dirty = true;
      return;
    }
  }
  for (char c : st.word) {
    int step = 40;
    switch (c) {
      case ';': if (page == 0) panBy(0, -step); break;
      case '.': if (page == 0) panBy(0, step); break;
      case ',': if (page == 0) panBy(-step * 3 / 2, 0); break;
      case '/': if (page == 0) panBy(step * 3 / 2, 0); break;
      case '=': case '+':
        // Zoom in by hand. When leaving the atlas while still following,
        // use my current position so the street map opens on me.
        dirMode = false;
        if (page) {
          page = 0;
          bool fromAtlas = isGlobe(vLevel);
          vLevel = min(vLevel + 1, MAX_LEVEL);
          if (isGlobe(vLevel)) clampAtlasCenter();
          else if (fromAtlas && follow) {
            double a, b;
            if (havePos(a, b)) { vLat = a; vLon = b; }
          }
          dirty = true;
        } else {
          bool fromAtlas = isGlobe(vLevel);
          setLevel(vLevel + 1);
          if (fromAtlas && !isGlobe(vLevel) && follow) {
            double a, b;
            if (havePos(a, b)) { vLat = a; vLon = b; dirty = true; }
          }
        }
        break;
      case '-': case '_':
        dirMode = false;
        if (page) {
          page = 0; vLevel = max(vLevel - 1, 0);
          if (isGlobe(vLevel)) {
            double a, b;
            if (havePos(a, b)) { vLat = a; vLon = b; follow = true; }
            clampAtlasCenter();
          }
          dirty = true;
        } else {
          bool wasAtlas = isGlobe(vLevel);
          setLevel(vLevel - 1);
          if (!wasAtlas && isGlobe(vLevel)) {
            double a, b;
            if (havePos(a, b)) { vLat = a; vLon = b; follow = true; clampAtlasCenter(); }
          }
          dirty = true;
        }
        break;
      default:
        if (repeat) break;
        switch (c) {
          case '0':
            dirMode = false; page = 0; follow = true;
            {
              double a, b;
              if (havePos(a, b)) { vLat = a; vLon = b; }
            }
            setLevel(0); dirty = true; break;
          case 'b': case 'B':
            brightIdx = (brightIdx + 1) % 4;
            M5Cardputer.Display.setBrightness(BRIGHT[brightIdx]);
            saveSettings();
            break;
          case 'c': case 'C': trailCnt = 0; trailHead = 0; pinValid = false; activeRoute.clear(); dirty = true; break;
          case 't': case 'T':
            trailOn = !trailOn;
            if (!trailOn) { trailCnt = 0; trailHead = 0; }
            saveSettings();
            showToast(trailOn ? "Trail: on" : "Trail: off");
            dirty = true;
            break;
          case 'f': case 'F': {
            // Where I am: recentre on my position (always north-up). From the
            // atlas this opens the street map at my place.
            dirMode = false;
            page = 0;
            double a, b;
            bool hp = havePos(a, b);
            if (hp) { vLat = a; vLon = b; if (isGlobe(vLevel)) vLevel = 15; }
            follow = hp;
            if (isGlobe(vLevel)) clampAtlasCenter();
            showToast(hp ? "Where I am" : "No position yet");
            dirty = true;
            break;
          }
          case 'j': case 'J': {
            bool liveNow = follow && motion.live();
            if (homeArmMs && millis() - homeArmMs < 3000) {
              homeLat = liveNow ? motion.lat() : vLat;
              homeLon = liveNow ? motion.lon() : vLon;
              homeValid = true;
              homeArmMs = 0;
              saveHome();
              showToast("Home set here");
              dirty = true;
            } else {
              homeArmMs = millis();
              if (homeValid) showToast(liveNow ? "J: move home to me  Del: delete" : "J: move home here  Del: delete");
              else showToast(liveNow ? "Press J again: home = my position" : "Press J again: home = crosshair");
            }
            break;
          }
          case 'k': case 'K': {
            bool liveNow = follow && motion.live();
            if (workArmMs && millis() - workArmMs < 3000) {
              workLat = liveNow ? motion.lat() : vLat;
              workLon = liveNow ? motion.lon() : vLon;
              workValid = true;
              workArmMs = 0;
              saveWork();
              showToast("Work set here");
              dirty = true;
            } else {
              workArmMs = millis();
              if (workValid) showToast(liveNow ? "K: move work to me  Del: delete" : "K: move work here  Del: delete");
              else showToast(liveNow ? "Press K again: work = my position" : "Press K again: work = crosshair");
            }
            break;
          }
          case '3':
            if (homeValid) {
              vLat = homeLat; vLon = homeLon;
              if (vLevel < 15) vLevel = 16;
              follow = false; dirMode = false; page = 0; dirty = true;
            } else showToast("No home yet: press J twice");
            break;
          case 'g': case 'G': {
            // Get me home: make Home the only stop, plan the route, start guidance.
            if (!homeValid) { showToast("No home yet: press J twice"); break; }
            waypoints.clear();
            Waypoint hw = {homeLat, homeLon, ""};
            snprintf(hw.name, sizeof(hw.name), "%s", "Home");
            waypoints.push_back(hw); wptSel = 0; saveWpts();
            bool reroute = activeRoute.size() >= 2;
            showToast(reroute ? "Rerouting home..." : "Routing home..."); drawBars();
            showBusy(reroute ? "Rerouting" : "Routing", "Home");
            if (reroute) playRerouteVoice();  // full clip first, then the routing work
            resetTrip();
            calcRoute(); setReplanFromLen();
            vLat = homeLat; vLon = homeLon;
            if (vLevel < 15) vLevel = 16;
            follow = false; page = 0; dirMode = true; dirty = true;
            voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0; voiceAlmost = false; voiceKick = true;
            showToast(activeRouteIsStreet ? "Home route ready!" : routeFailReason);
            break;
          }
          case 'n': case 'N': {
            nightMode = (nightMode + 1) % 3;
            char t[40];
            snprintf(t, sizeof(t), "Night mode: %s", NIGHT_NAMES[nightMode]);
            showToast(t);
            saveSettings();
            updateDark();
            dirty = true;
            break;
          }
          case 'd': case 'D': {
            sleepIdx = (sleepIdx + 1) % 5;
            char t[40];
            snprintf(t, sizeof(t), "Auto sleep: %s", SLEEP_NAMES[sleepIdx]);
            showToast(t);
            saveSettings();
            break;
          }
          case 'r': case 'R':
            dirMode = !dirMode;
            voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0; voiceAlmost = false;
            if (dirMode) voiceKick = true;
            if (dirMode) {
              page = 0;
              if (voiceOn && !voiceHaveClips()) showToast("No voice: /map/voice.pak");
              else if (!activeRoute.empty() && !activeRouteIsStreet) showToast(routeFailReason);
              else showToast("Direction mode: R for map");
              voicePromptNow();
            }
            dirty = true;
            break;
          case 'v': case 'V':
            voiceOn = !voiceOn;
            if (!voiceOn) { M5Cardputer.Speaker.stop(); if (voiceBuf) { free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0; } }
            if (voiceOn && !voiceHaveClips()) showToast("No voice: /map/voice.pak");
            else if (voiceOn) {
              voiceLastKind = -1; voiceLastTurn = -1;
              if (voicePlay("v_on", nullptr)) showToast("Voice: on");
              else showToast(voiceErr);
            } else showToast("Voice: off");
            saveSettings();
            break;
          case 'e': case 'E': {
            etaMode = (etaMode + 1) % 3;
            char t[48];
            if (etaMode == 2) snprintf(t, sizeof(t), "Mode: Drive (road class speeds)");
            else if (ukUnits) snprintf(t, sizeof(t), "Mode: %s (%.0f mph)", ETA_NAMES[etaMode], ETA_MPH[etaMode]);
            else snprintf(t, sizeof(t), "Mode: %s (%.0fkm/h)", ETA_NAMES[etaMode], ETA_KMH_METRIC[etaMode]);
            saveSettings();
            // Walk and Cycle use the same roads and costs in this firmware
            // (same edges, same penalties, same node masks), so switching
            // between them only changes ETA and prompt timing. Drive needs a
            // new route. Wait 800 ms for more E presses, then replan once for
            // the final mode only when the route profile really changed.
            // Replan only when there is a live route. Saved or leftover
            // waypoints with no active route must not start a route by themselves.
            if (!waypoints.empty() && activeRoute.size() >= 2) {
              bool sameFoot = (activeRouteMode == 0 || activeRouteMode == 1) && etaMode != 2;
              if (sameFoot) {
                modeReplanPending = false;
                voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1;
                voiceAlmost = false; voiceKick = true;
              } else {
                modeReplanPending = true;
                modeReplanDue = millis() + 800;
              }
            } else {
              modeReplanPending = false;
            }
            showToast(t);
            dirty = true;
            break;
          }
          case 'u': case 'U':
            ukUnits = !ukUnits;
            saveSettings();
            showToast(ukUnits ? "Units: UK (mi/yd/mph)" : "Units: Metric (km/m)");
            dirty = true;
            break;
          case 'm': case 'M': {
            volIdx = (volIdx + 1) % 5;
            M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
            saveSettings();
            char t[48];
            snprintf(t, sizeof(t), "Volume: %s (%d/5)", VOL_NAMES[volIdx], volIdx + 1);
            showToast(t);
            if (VOL_LEVELS[volIdx]) M5Cardputer.Speaker.tone(1800, 100);
            break;
          }
          case 'p': case 'P': saveSyncPoint(); break;
          case 's': case 'S': searchRoute = false; searchReturnPage = 0; pickForWpt = false; page = PAGE_SEARCH; dirty = true; break;
          case 'h': case 'H': page = 3; dirty = true; break;
        }
    }
  }
}


static void splash(const char *msg) {
  auto &d = M5Cardputer.Display;
  const uint16_t bg = 0x08E7;      // dark navy blue
  const uint16_t accent = 0xFEA0;  // signal yellow
  const uint16_t soft = 0x7DFF;    // soft cyan
  const uint16_t tag = 0x9CF7;     // muted steel cyan
  static bool baseDrawn = false;
  const int W = d.width(), H = d.height();
  if (!baseDrawn) {
    baseDrawn = true;
    d.fillScreen(bg);
    // Ring border: yellow outer ring with a quiet inner ring.
    d.drawRoundRect(5, 5, W - 10, H - 10, 18, accent);
    d.drawRoundRect(8, 8, W - 16, H - 16, 15, 0x1D8A);
    // Small yellow rule over the brand.
    d.fillSmoothRoundRect(W / 2 - 18, 25, 36, 3, 2, accent);
    d.setFont(&fonts::FreeSansBold12pt7b);
    d.setTextColor(0xFFFF);
    d.setCursor((W - d.textWidth("O-NAV")) / 2, 34);
    d.print("O-NAV");
    d.setFont(&fonts::FreeSans9pt7b);
    d.setTextColor(tag);
    d.setCursor((W - d.textWidth("Offline GPS map")) / 2, 61);
    d.print("Offline GPS map");
    // Hairline between brand and status.
    d.drawFastHLine(W / 2 - 46, 83, 92, 0x1D8A);
  }
  // Update only the status line, so there is no screen flash between steps.
  d.fillRect(14, 96, W - 28, 20, bg);
  if (msg && msg[0]) {
    bool warn = !strncmp(msg, "No ", 3) || !strncmp(msg, "Out ", 4);
    d.setFont(&fonts::FreeSans9pt7b);
    d.setTextColor(warn ? accent : soft);
    d.setCursor((W - d.textWidth(msg)) / 2, 100);
    d.print(msg);
  }
}

void setup() {
  auto cfg = M5.config();
#if !defined(BOARD_ID)
  cfg.fallback_board = m5::board_t::board_M5CardputerADV;  // ADV speaker codec (ES8311) if detection is unsure
#endif
  M5Cardputer.begin(cfg, true);

  M5Cardputer.Display.setRotation(1);
  if (M5Cardputer.Display.width() < M5Cardputer.Display.height()) M5Cardputer.Display.setRotation(0);
  M5Cardputer.Display.setBrightness(BRIGHT[brightIdx]);
  pinMode(LORA_NSS, OUTPUT);
  digitalWrite(LORA_NSS, HIGH);
  // Start the GPS UART before SD setup so no NMEA data is missed.
  gnss.begin(Serial1, GPS_RX, GPS_TX, GPS_BAUD);

  splash("Starting SD card...");
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);

  static const uint32_t SD_FREQS[] = {20000000, 10000000, 4000000};
  for (uint32_t fq : SD_FREQS) {
    sdOk = SD.begin(SD_CS, SPI, fq, "/sd", 8);
    if (sdOk) { sdFreq = fq; break; }
    SD.end();
    delay(100);
  }
  mapRenderer.begin();

  if (sdOk) {
    tilesOk = SD.exists("/map/tiles/0/0/0.png");
    loadGcj();
    loadLast();
    loadRoadIndex();
    voiceScanned = false;
    placesOk = placeSearch.begin();
    loadHome();
    loadWork();
    loadWpts();
    loadRecents();
    loadSettings();
    M5Cardputer.Display.setBrightness(BRIGHT[brightIdx]);
    darkNow = nightMode == 1 || (nightMode == 2 && sunIsDown());
    mapRenderer.dark = darkNow;
  }
  M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
  motion.begin();
  topBar.setColorDepth(16);
  topBar.createSprite(SCR_W, TOP_H);
  botBar.setColorDepth(16);
  botBar.createSprite(SCR_W, BOT_H);
  view.setColorDepth(16);
  if (!view.createSprite(SCR_W, MAP_H)) {
    splash("Out of memory");
    while (true) delay(1000);
  }
  if (mapRenderer.packCount() > 0) tilesOk = true;

  if (!sdOk) splash("No SD card: no atlas or map");
  else if (!tilesOk) splash("No map data in /map/tiles");
  if (!sdOk || !tilesOk) delay(1500);
  M5Cardputer.Display.fillScreen(0x0000);
  if (havePos(vLat, vLon)) {
    // Open on the atlas at my place. It stays in atlas view until F opens the
    // street map, or = / - zoom in or out. Panning releases follow.
    page = 0; dirMode = false; follow = true;
    vLevel = GLOBE_LEVELS - 1;
    clampAtlasCenter();
  } else {
    page = PAGE_HOME;
  }
  dirty = true;
}

void loop() {
  gnss.poll();
  gnss.autoDetectTick();
  uint32_t now = millis();
  motion.update(now, gnss.fix);
  handleKeys();
  // The voice buffer stays allocated between prompts (see voicePlay); it is
  // freed before routing or when voice is turned off.
  // Apply a pending travel-mode change after the key presses stop.
  if (modeReplanPending && (int32_t)(millis() - modeReplanDue) >= 0) {
    modeReplanPending = false;
    if (!waypoints.empty() && activeRoute.size() >= 2) {
      // Fast E presses can land back on Walk/Cycle after passing Drive.
      if ((activeRouteMode == 0 || activeRouteMode == 1) && etaMode != 2) {
        voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1;
        voiceAlmost = false; voiceKick = true;
      } else {
        showToast("Rerouting...");
        drawBars();
        showBusy("Rerouting", "Travel mode");
        playRerouteVoice();  // full clip first, then the routing work
        bool ok = replanRest();
        if (ok) {
          setReplanFromLen();
          showToast("Route ready!");
        } else if (activeRouteIsStreet) {
          char ft[64];
          snprintf(ft, sizeof(ft), "Reroute failed %s", routeFailReason);
          showToast(ft);
        }
      }
      dirty = true;
    }
  }

  addTrail();
  // Trip data for the arrival summary: GPS distance and moving time.
  if (activeRoute.size() >= 2 && motion.live() && motion.gpsFresh()) {
    uint32_t tn = millis();
    double la = motion.lat(), lo = motion.lon();
    if (!tripLastFixMs) { tripLastLat = la; tripLastLon = lo; tripLastFixMs = tn; }
    else if (tn - tripLastFixMs >= 400) {
      double d = geo::distM(tripLastLat, tripLastLon, la, lo);
      uint32_t dt = tn - tripLastFixMs;
      if (d < 250.0 && dt < 10000 && motion.speedKmh() >= 1.5f) { tripDistM += d; tripMoveMs += dt; }
      tripLastLat = la; tripLastLon = lo; tripLastFixMs = tn;
    }
  } else if (activeRoute.size() < 2) resetTrip();
  if (now - lastSave > 60000) { lastSave = now; saveLast(); }


  static double drawnLat = 1e9, drawnLon = 1e9;
  if (follow && motion.live() && page == 0) {
    vLat = motion.lat(); vLon = motion.lon();
    // Redraw the map after a few pixels of movement, not every fix. This
    // keeps tile decode work and battery use down while walking or driving.
    double thr = isGlobe(vLevel) ? 0.05 : geo::metersPerPixel(vLat, mapZ(vLevel)) * 4.0;
    if (geo::distM(drawnLat, drawnLon, vLat, vLon) > thr) dirty = true;
  }


  // Use a fresh timestamp: handleKeys() may set lastKeyMs after the older
  // `now` above, and unsigned subtraction would underflow and sleep at once.
  uint32_t sleepNow = millis();
  if (!lastKeyMs) lastKeyMs = sleepNow;
  if (!screenOff && !peekActive && SLEEP_OPTS[sleepIdx] && (int32_t)(sleepNow - lastKeyMs) > (int32_t)SLEEP_OPTS[sleepIdx]) {
    screenOff = true;
    M5Cardputer.Display.setBrightness(0);
    M5Cardputer.Display.sleep();
  }
  if (screenOff) {
    if (follow && motion.live()) { vLat = motion.lat(); vLon = motion.lon(); }
    // Force the bars to be sent again when the screen wakes.
    topBarValid = false; botBarValid = false;
    // Do not return: GPS, voice and off-route checks keep working while asleep.
  }

  static uint32_t lastDarkCheck = 0;
  if (now - lastDarkCheck > 5000) { lastDarkCheck = now; updateDark(); }


  if (page == PAGE_SEARCH && sPending && placesOk && !M5Cardputer.Keyboard.isPressed() && now - sTypedMs > 250) { runSearch(); dirty = true; }
  if ((page == PAGE_SEARCH || page == PAGE_COORD) && now - lastViewDraw > 500) dirty = true;


  bool periodic = page != 0 || isGlobe(vLevel) || dirMode;
  if (dirMode && page == 0 && motion.live()) {
    static double nLat = 1e9, nLon = 1e9;
    if (geo::distM(nLat, nLon, motion.lat(), motion.lon()) > 4.0) { nLat = motion.lat(); nLon = motion.lon(); dirty = true; }
  }
  if (page == 0 && !isGlobe(vLevel) && !follow && motion.live()) {
    static double mLat = 1e9, mLon = 1e9;
    if (geo::distM(mLat, mLon, motion.lat(), motion.lon()) > geo::metersPerPixel(vLat, mapZ(vLevel))) {
      mLat = motion.lat(); mLon = motion.lon(); dirty = true;
    }
  }
  bool settling = deferUntil && (int32_t)(now - deferUntil) < 0;
  if (!settling) deferUntil = 0;
  if (!screenOff && !settling && (dirty || (periodic && now - lastViewDraw > 1000))) {
    drawnLat = vLat; drawnLon = vLon;
    renderView();
  }
  // Voice works on the map page and in direction mode, even while the screen is off.
  if (screenOff) {
    if (motion.live() && !activeRoute.empty()) {
      static uint32_t lastSleepVoiceMs = 0;
      if (voiceKick || now - lastSleepVoiceMs > 500) {
        lastSleepVoiceMs = now;
        NavResult vn = computeNav(motion.lat(), motion.lon(), true);
        if (voiceOn) {
          voiceKick = false;
          voiceTick(vn);
          voiceEtaTick(vn);
          if (voiceErr[0]) { showToast(voiceErr); voiceErr[0] = 0; }
        } else voiceKick = false;
        // Auto-sleep peek: dim the screen on 50 m before a maneuver.
        if (SLEEP_OPTS[sleepIdx] && navIsManeuver(vn) && vn.turnM > 0.0 && vn.turnM <= 50.0) {
          screenOff = false;
          peekActive = true;
          peekUntilMs = now + 5000;
          M5Cardputer.Display.wakeup();
          M5Cardputer.Display.setBrightness(BRIGHT[brightIdx == 0 ? 0 : 1]);
          dirty = true; lastBarDraw = 0; topBarValid = false; botBarValid = false;
        }
      }
    } else voiceKick = false;
  } else if (voiceOn && page == 0 && motion.live() && !activeRoute.empty()) {
    // Voice runs here for both the map and the guide page. It no longer
    // waits for the guide redraw, so prompts arrive on time.
    static uint32_t lastMapVoiceMs = 0;
    if (voiceKick || now - lastMapVoiceMs > 500) {
      lastMapVoiceMs = now;
      voiceKick = false;
      NavResult vn = computeNav(motion.lat(), motion.lon(), true);
      voiceTick(vn);
      voiceEtaTick(vn);
      if (voiceErr[0]) { showToast(voiceErr); voiceErr[0] = 0; }
    }
  } else voiceKick = false;
  // Pocket double-tap: repeat the current maneuver and the ETA.
  if (motion.takeTap()) {
    if (voiceOn && activeRoute.size() >= 2 && motion.live() && !M5Cardputer.Speaker.isPlaying()) {
      voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceAlmost = false;
      voiceEtaNext = 0; voiceEtaForce = true;
      voicePromptNow();
    }
  }
  // Peek wake: stay dim while a maneuver is within 50 m, then sleep 5 s after
  // the last one is passed. A key press cancels it (see handleKeys).
  if (peekActive) {
    static uint32_t lastPeekMs = 0;
    if (now - lastPeekMs >= 400) {
      lastPeekMs = now;
      bool near = false;
      if (motion.live() && !activeRoute.empty()) {
        NavResult pn = computeNav(motion.lat(), motion.lon(), true);
        near = navIsManeuver(pn) && pn.turnM > 0.0 && pn.turnM <= 50.0;
      }
      if (near) peekUntilMs = now + 5000;
      else if ((int32_t)(now - peekUntilMs) >= 0) {
        peekActive = false;
        screenOff = true;
        M5Cardputer.Display.setBrightness(0);
        M5Cardputer.Display.sleep();
        topBarValid = false; botBarValid = false;
      }
    }
  }
  // Route checks are heavy on long routes. Run them 2.5 times a second,
  // not every loop tick. A 5 ms loop stays free for keys and the screen.
  static uint32_t lastNavCheckMs = 0;
  bool navDue = (uint32_t)(now - lastNavCheckMs) >= 400;
  if (navDue) lastNavCheckMs = now;
  if (navDue && !waypoints.empty() && motion.live() && !activeRoute.empty()) {
    double offM = distToRouteM(motion.lat(), motion.lon());
    static uint32_t offSinceMs = 0, lastReplanMs = 0;
    static bool offWarned = false;
    // Wider off-route limit for noisy city GPS, and no checks just after a
    // new plan (the start position may be from before the slow calculation).
    // Walk uses a tighter limit (35 m) and a shorter wait/cooldown so a
    // missed hidden path entrance is reported sooner; the good-fix gate
    // still rejects GPS jumps.
    double limitM = etaMode == 0 ? 35.0 : (etaMode == 1 ? 60.0 : 50.0);
    uint32_t confirmMs = etaMode == 0 ? 3000u : 5000u;
    uint32_t replanGapMs = etaMode == 0 ? 10000u : 15000u;
    // Ignore a poor-accuracy fix for rerouting; wait for a better fix.
    bool goodFix = gnss.fix.hdop <= 5.0f || gnss.fix.hdop > 50.0f;
    bool canReplan = motion.gpsFresh();  // do not replan from dead reckoning
    bool afterPlan = (int32_t)(now - offRouteHoldMs) < 0;
    if (offM > limitM && goodFix && canReplan && !afterPlan) {
      // Off the route: wait 5 s to be sure it is not a GPS jump, then replan
      // from the current position. Old route is kept if replan fails.
      if (!offSinceMs) {
        offSinceMs = now;
        // Warn once that the route was left, before the reroute runs.
        if (voiceOn && voiceHasClip("a_offroute") && !M5Cardputer.Speaker.isPlaying()) {
          if (voicePlay("a_offroute", nullptr)) { voiceLastMs = now; offWarned = true; }
        }
      }
      if (now - offSinceMs > confirmMs && now - lastReplanMs > replanGapMs) {
        offSinceMs = 0; offWarned = false;
        bool wasStreet = activeRouteIsStreet;
        showToast("Rerouting...");
        drawBars();
        showBusy("Rerouting", pinName[0] ? pinName : "Destination");
        playRerouteVoice();  // full clip first, then the routing work
        if (replanRest()) {
          setReplanFromLen();
          showToast("Route updated");
          lastRouteLat = motion.lat(); lastRouteLon = motion.lon();
        } else if (wasStreet) {
          showToast(routeFailReason[0] ? routeFailReason : "Route failed");
        }
        lastReplanMs = millis();  // count the gap from the end of the slow replan
        dirty = true;
      }
    } else {
      if (offWarned) {
        offWarned = false;
        if (voiceOn && voiceHasClip("a_back") && !M5Cardputer.Speaker.isPlaying()) {
          if (voicePlay("a_back", nullptr)) voiceLastMs = now;
        }
      }
      offSinceMs = 0;
      // On route: re-plan the rest as you get nearer (at 20, 10 and 5 km).
      // The 5 km plan uses the detailed street file (roads_hi) for the end.
      if (canReplan && replanNextM > 0.0 && activeRouteIsStreet) {
        NavResult rn = computeNav(motion.lat(), motion.lon(), true);
        if (rn.remainM > 300.0 && rn.remainM <= replanNextM) {
          if (replanRest()) {
            if (rn.remainM > 15000.0) replanNextM = 10000.0;
            else if (rn.remainM > 7500.0) replanNextM = 5000.0;
            else replanNextM = 0.0;
          } else replanNextM = 0.0;
          dirty = true;
        }
      }
    }
  }
  // Short beep when a turn has been passed on the route, so the user knows
  // the turn was taken before the next voice prompt.
  if (navDue && activeRoute.size() >= 2 && motion.live() && motion.gpsFresh()) {
    NavResult bn = computeNav(motion.lat(), motion.lon(), true);
    bool isTurn = bn.kind == NAV_SLIGHT_L || bn.kind == NAV_SLIGHT_R || bn.kind == NAV_LEFT ||
                  bn.kind == NAV_RIGHT || bn.kind == NAV_SHARP_L || bn.kind == NAV_SHARP_R ||
                  bn.kind == NAV_UTURN;
    int curTurn = isTurn ? bn.turnId : -1;
    if (curTurn != navBeepTurnId) {
      if (navBeepTurnId >= 0 && navProgSeg >= navBeepTurnId) {
        if (voiceOn && !M5Cardputer.Speaker.isPlaying()) M5Cardputer.Speaker.tone(1800, 60);
        // Give the GPS a moment to settle after a turn before checking off-route.
        if ((int32_t)(now + 8000 - offRouteHoldMs) > 0) offRouteHoldMs = now + 8000;
      }
      navBeepTurnId = curTurn;
    }
  }
  // Auto-arrival: stop guidance a moment after reaching the destination.
  // Works in guide mode, on the map page and on other pages with the screen off.
  if (navDue && motion.live() && activeRoute.size() >= 2 && motion.gpsFresh()) {
    static uint32_t arriveSince = 0;
    NavResult an = computeNav(motion.lat(), motion.lon(), true);
    if (an.kind == NAV_ARRIVE) {
      if (!arriveSince) arriveSince = now;
      if (now - arriveSince > 2500) {
        arriveSince = 0;
        char t[72];
        if (tripDistM >= 5.0 && tripMoveMs >= 1000) {
          char ds[20], tm[16];
          fmtDist((float)(tripDistM / 1000.0), ds);
          int tmin = (int)lround(tripMoveMs / 60000.0);
          if (tmin < 1) tmin = 1;
          fmtEta(tmin, tm, sizeof(tm));
          double spd = (tripDistM / 1000.0) / (tripMoveMs / 3600000.0);  // km/h
          if (ukUnits) snprintf(t, sizeof(t), "Trip %s  %s  avg %.1fmph", ds, tm, spd * 0.621371);
          else snprintf(t, sizeof(t), "Trip %s  %s  avg %.1fkm/h", ds, tm, spd);
        } else {
          snprintf(t, sizeof(t), "Arrived: %s", pinName[0] ? pinName : "Destination");
        }
        activeRoute.clear(); activeRouteKm = 0.0; activeRouteIsStreet = false;
        waypoints.clear(); saveWpts(); wptSel = 0;
        dirMode = false; follow = true;
        voiceEtaNext = -1;
        showToast(t);
        toastUntil = millis() + 6000;
        if (voiceOn && voiceHasClip("a_trip") && !M5Cardputer.Speaker.isPlaying()) {
          if (voicePlay("a_trip", nullptr)) voiceLastMs = millis();
        }
        dirty = true;
      }
    } else arriveSince = 0;
  }
  if (!screenOff && (barsDirty || now - lastBarDraw > 500)) { barsDirty = false; lastBarDraw = now; drawBars(); }
  delay(5);
}
