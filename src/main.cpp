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
static bool mapPanned = false;  // user panned the map since the route was planned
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
static bool sPending = false, sSearched = false, sNearby = false, sRecentPlaces = false;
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
static bool voiceHeadDone = false;  // "Head north." said once at the route start
// ETA mode: 0 walk, 1 cycle, 2 drive (key E)
static int etaMode = 0;
static int activeRouteMode = -1;  // travel mode that built activeRoute (-1 unknown)
static const float ETA_MPH[] = {3.0f, 10.0f, 20.0f};  // UK: walk, cycle, drive (city)
static const float ETA_KMH_METRIC[] = {5.0f, 15.0f, 30.0f};
static bool ukUnits = true;  // true: miles, yards, mph. false: km, m, km/h (key U)
static int volIdx = 4;  // volume step 0..4 (key M / L), default Max
static const int VOL_STEPS = 5;
static const uint8_t VOL_LEVELS[] = {100, 150, 200, 230, 255};
static const char *VOL_NAMES[] = {"Min", "Low", "Mid", "High", "Max"};
static const char *ETA_NAMES[] = {"Walk", "Cycle", "Drive"};
static bool voiceHaveClips();
static void playRerouteVoice(const char *clip = nullptr);
static void playRouteVoice(bool reroute, int destKind, int presetNum);
static void showBusy(const char *title, const char *sub);
static int voiceClipCount();
static const char *voiceDirName();
static uint8_t *voiceBuf = nullptr;
static size_t voiceBufCap = 0;  // reusable voice buffer, freed before routing
// A long clip plays in chunks. Two half buffers (VOICE_HALF each, 0.5 s at
// 12 kHz) are queued one after the other on one speaker channel, so the
// next chunk is already waiting when the current one ends: no gap and no
// breakup. Total voice RAM stays VOICE_CHUNK (12 kB). A clip can be any
// length up to VOICE_CLIP_MAX, which lets one clip hold a full detailed
// sentence.
static const size_t VOICE_CHUNK = 12000;
static const size_t VOICE_HALF = VOICE_CHUNK / 2;
static const uint8_t VOICE_CH = 1;                     // speaker virtual channel for voice
static volatile bool voiceBufBusy[2] = {false, false};  // half still in the speaker queue
static void voiceBufRelease(void *args, const void *data, uint8_t channel);
static bool voiceInited = false;
static const uint32_t VOICE_CLIP_MAX = 200000;
static uint32_t voiceContLeft = 0;     // data bytes of the current clip left to play
static uint32_t voiceContFileOff = 0;  // file offset where the next chunk starts
static uint32_t voiceContRate = 0;
static bool voiceContInPack = true;
static char voiceContName[24] = "";
static char voiceContPath[72] = "";
// Pending clip queue: a prompt plays one clip at a time, through one small
// buffer, so a long prompt never needs one big heap block. Kind 0 = "for X"
// tail that is only true while the route is straight; kind 2 = the rest of a
// prompt that has already started (always finish the sentence).
static const int VOICE_PEND_MAX = 6;
static char voicePend[VOICE_PEND_MAX][24];
static uint8_t voicePendKind[VOICE_PEND_MAX];
static uint8_t voicePendN = 0;
static uint32_t voicePendMs = 0;
static void voicePendClear() { voicePendN = 0; voiceContLeft = 0; }
static void voicePendPush(const char *name, uint8_t kind) {
  if (!name || !name[0]) return;
  if (voicePendN == 0) voicePendMs = millis();
  if (voicePendN >= VOICE_PEND_MAX) {
    // Make room: drop the oldest queued clip.
    memmove(voicePend[0], voicePend[1], sizeof(voicePend[0]) * (VOICE_PEND_MAX - 1));
    memmove(voicePendKind, voicePendKind + 1, VOICE_PEND_MAX - 1);
    voicePendN = VOICE_PEND_MAX - 1;
  }
  snprintf(voicePend[voicePendN], sizeof(voicePend[0]), "%s", name);
  voicePendKind[voicePendN] = kind;
  voicePendN++;
}
static int voiceLastKind = -1, voiceLastBucket = -1, voiceLastTurn = -1;
static int voiceStage = 0;  // prompts said for the current turn: 0 none, 1 intro, 2 advance, 3 at the turn, 4 close prompt
static int voiceAnnouncedTurn = -1;  // next turn already named in a "then ..." prompt
static int voiceStraightJunctionLast = -1;  // straight-through junction already confirmed
static int navBeepPending = 0;  // turn passed; beep as soon as the speaker is free
static uint32_t navBeepDoneMs = 0;  // when the turn-passed beep played
static bool voiceAlmost = false;
static uint32_t voiceLastMs = 0;
static bool routeVoiceSuspended = false;  // wait for a valid replan or rejoin after reroute failure
static char voiceLastSig[128] = "";  // last spoken clip set, to stop repeats
static uint32_t voiceLastSigMs = 0;
// Recent prompts: a brief flick to another turn and back must not make the
// same prompt play twice. Keep the last few (clip set, turn, time).
static const int VOICE_HIST_N = 6;
static char voiceHistSig[VOICE_HIST_N][128];
static int voiceHistTurn[VOICE_HIST_N];
static uint32_t voiceHistMs[VOICE_HIST_N];
static int voiceHistNext = 0;
static int voiceSayTurn = -2;         // current prompt turn node (set per tick)
static bool voiceForceDup = false;  // tap / R: repeat even if just said
static int voiceEtaNext = -1;  // spoken ETA stage: 0 = "Estimated arrival time", 1 = the time, -1 = done
static bool voiceEtaForce = false;  // tap-to-repeat: allow ETA next to a turn
static uint32_t voiceEtaLastMs = 0;  // when the ETA was last started (stop repeat after quick reroutes)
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
static uint32_t presetArmMs = 0;  // P pressed, waiting for preset save digit 1-9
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
  // In the route simulator, the map camera (vLat/vLon) is the fake pose.
  // Use it first so the marker, route trim and instructions can never fall
  // back to the real GPS position while the sim is running.
  if (motion.simActive()) { lat = vLat; lon = vLon; return true; }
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
    if (h >= 0 && h < VOL_STEPS) volIdx = h;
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
static int savedRenameIdx = -1;  // savedLocs entry being renamed
static char coordLatStr[24] = "", coordLonStr[24] = "";
struct RoutePt { float lat, lon; uint8_t xing, cls; };  // xing=1: real junction node; cls: road class of the edge into this point
static std::vector<RoutePt> activeRoute;
static double activeRouteKm = 0.0, lastRouteLat = 1e9, lastRouteLon = 1e9;
// Trip data for the arrival summary (distance and moving time from GPS).
static double tripDistM = 0.0, tripLastLat = 0.0, tripLastLon = 0.0;
static uint32_t tripMoveMs = 0, tripLastFixMs = 0;
static void resetTrip() { tripDistM = 0.0; tripMoveMs = 0; tripLastFixMs = 0; }
static bool activeRouteIsStreet = false;
// Route simulator (key I): a fake position that moves along activeRoute so
// voice prompts and guidance can be tested indoors, with no GPS fix.
static bool simOn = false;
static bool locMoved = false;  // "Start here": fake location for every feature
static size_t simSeg = 0;       // segment activeRoute[simSeg]..[simSeg+1]
static double simSegM = 0.0;    // metres into that segment
static uint32_t simLastMs = 0;
static uint32_t routeGen = 0;   // bumped by calcRoute()
static uint32_t simGen = 0;     // routeGen the sim position belongs to
static int navProgSeg = 0;  // last matched route segment (moves forward only)
static std::vector<uint32_t> routeLegEnds;  // activeRoute index of each stop
static double replanNextM = 0.0;  // re-plan remaining route when closer (20/10/5 km)
static uint32_t offRouteHoldMs = 0;  // ignore brief off-route after a new plan
static int navBeepTurnId = -1;  // last turn node seen, for the turn-done beep
static const char *routeFailReason = "No roads: use O-NAV Sync";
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
  // Same presets in the format O-NAV Sync reads for its preset place list.
  // Sync point has its own list entry (Map app point), so leave it out here.
  File fp = SD.open("/map/presets.txt", FILE_WRITE);
  if (fp) {
    for (const auto &w : savedLocs) {
      if (strcmp(w.name, "Sync point") == 0) continue;
      fp.printf("P %.6f %.6f 16 %s\n", w.lat, w.lon, w.name);
    }
    fp.close();
  }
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
static bool deleteRecentAt(int idx) {
  if (idx < 0 || idx >= (int)recents.size()) return false;
  recents.erase(recents.begin() + idx);
  saveRecents();
  return true;
}
static int findRecent(double lat, double lon, const char *name) {
  for (int i = 0; i < (int)recents.size(); i++) {
    if (strcmp(recents[i].name, name) == 0 && fabs(recents[i].lat - lat) < 1e-5 && fabs(recents[i].lon - lon) < 1e-5) return i;
  }
  return -1;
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

static bool snapPosToRoute(double &lat, double &lon);
static bool streetMatch(double rawLat, double rawLon, double &outLat, double &outLon);

// Add (or update) a named preset in savedLocs. The Go button reaches the
// presets in order: 3 = first saved preset, 4 = second, and so on.
// Returns the savedLocs index, or -1 when the list is full.
// Quick save for P then 1-9: write the current map point (or live GPS point)
// into preset slot 1-9, like the map card "Save preset". Existing presets
// keep their name and move here. A new slot takes the place name or
// "Map point". Returns the savedLocs index, or -1 on failure.
static int savePresetAt(int idx) {
  if (idx < 0 || idx >= 24) return -1;
  double la = vLat, lo = vLon;
  if (follow && motion.live()) { la = motion.lat(); lo = motion.lon(); }
  if (idx < (int)savedLocs.size()) {
    savedLocs[idx].lat = la; savedLocs[idx].lon = lo;
    savedSel = idx;
    saveWpts();
    return idx;
  }
  if (idx > (int)savedLocs.size()) {
    char t[40]; snprintf(t, sizeof(t), "Save preset %d first", (int)savedLocs.size() + 1);
    showToast(t);
    return -1;
  }
  if (savedLocs.size() >= 24) { showToast("Preset list full"); return -1; }
  char nm[32];
  const char *base = "Map point";
  if (pinValid && pinName[0] && geo::distM(pinLat, pinLon, la, lo) < 25.0) base = pinName;
  snprintf(nm, sizeof(nm), "%.31s", base);
  Waypoint w = {la, lo, ""};
  strncpy(w.name, nm, 31); w.name[31] = 0;
  savedLocs.push_back(w);
  savedSel = idx;
  saveWpts();
  return idx;
}

static int addSavedPreset(double lat, double lon, const char *name) {
  if (!name || !name[0]) name = "Place";
  char nm[32];
  snprintf(nm, sizeof(nm), "%.31s", name);
  for (int i = 0; i < (int)savedLocs.size(); i++) {
    auto &s = savedLocs[i];
    if ((fabs(s.lat - lat) < 1e-5 && fabs(s.lon - lon) < 1e-5) || strcmp(s.name, nm) == 0) {
      // Same place or same name: update the preset in place, like Home/Work.
      s.lat = lat; s.lon = lon;
      strncpy(s.name, nm, 31); s.name[31] = 0;
      saveWpts();
      return i;
    }
  }
  if (savedLocs.size() >= 24) { showToast("Preset list full"); return -1; }
  Waypoint w = {lat, lon, ""};
  strncpy(w.name, nm, 31); w.name[31] = 0;
  savedLocs.push_back(w);
  savedSel = (int)savedLocs.size() - 1;
  saveWpts();
  return (int)savedLocs.size() - 1;
}

static void addTrail() {
  if (!trailOn || simOn || locMoved) return;  // never mix a fake position into the trail
  if (!motion.live()) return;
  uint32_t now = millis();
  if (now - lastTrailMs < 2000) return;
  if (trailCnt) {
    const TrailPt &p = trail[(trailHead + TRAIL_N - 1) % TRAIL_N];
    if (geo::distM(p.lat, p.lon, motion.lat(), motion.lon()) < 15) return;
  }
  lastTrailMs = now;
  double tla = motion.lat(), tlo = motion.lon();
  snapPosToRoute(tla, tlo);
  trail[trailHead] = {(float)tla, (float)tlo};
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
  if (mode == 1) {                                  // cycle: one-way rules apply
    if (flags & 0x100) return false;                // one-way, wrong way
    return true;                                    // paths, pedestrian streets, bike gaps
  }
  return true;                                      // walk: one-way does not matter
}
static inline float edgeCostM(uint16_t flags, uint16_t distM, int mode) {
  float c = (float)distM;
  int cls = roadClass(flags);
  if (cls == 0) return c;
  if (mode == 2) {                                  // drive: small push off local streets
    if (cls == 3) return c * 1.05f;
    return c;
  }
  // Walk: prefer footways/paths (class 5) and pedestrian streets (class 4),
  // but keep the road penalty small so the route stays direct. A big penalty
  // (2x / 1.7x) made the walker take long detours just to stay on a path.
  if (mode == 0) {
    if (cls == 5) return c;
    if (cls == 4) return c;
    if (cls == 2) return c * 1.10f;
    if (cls == 3) return c * 1.05f;
    return c;
  }
  // Cycle: prefer streets over park paths and pedestrian walkways.
  if (mode == 1) {
    if (cls == 5) return c * 1.03f;
    if (cls == 4) return c * 1.05f;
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
      // Keep the point before a road-type change, so the path prompt can see
      // where the route leaves a street or a footpath.
      if (b.cls && pt.cls && b.cls != pt.cls) break;
      // Keep junction nodes: a turn is measured at the junction node.
      if (b.xing) break;
      if (abl < 0.5 || bcl < 0.5) { w--; continue; }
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

// Edge lists are read from SD in 512-byte blocks (64 edges). Neighbouring
// nodes share a block, and sequential scans (snapping, reverse-table build)
// and nearby A* nodes then cost far fewer SD reads. 16 blocks = 8 KB.
static const int EDGE_BLK_EDGES = 64;
static const int EDGE_CACHE_BLOCKS = 16;
struct EdgeCacheBlk { uint32_t blk; RoadEdge e[EDGE_BLK_EDGES]; };

// Search node budget for one A* run. The node arrays cost 36 B per node at
// worst and 48 KB of heap stays free for route vectors and audio, so a small
// heap gets a smaller search.
static int routeNodeBudget() {
  int maxLoc = 3000;
  uint32_t freeH = ESP.getFreeHeap();
  while (maxLoc > 300 && (uint32_t)maxLoc * 36u + 48000u > freeH) maxLoc = (maxLoc * 3) / 5;
  return maxLoc;
}

// A box with more than this many times the node budget is 'too dense'. Loading
// it keeps only the nodes closest to the straight line, and a short city leg
// still routes fine that way (host check: 0.8 km leg, 10.7k box nodes thinned
// to a 650-node budget gives the 0.97 km park route). Only boxes far over the
// budget are cut in smaller pieces first. 10 was too strict for busy London
// streets and made short legs fall back to main roads.
static const uint32_t DENSE_BOX_LIMIT = 20;

// Count the nodes in the search box straight from the RD03 grid index. A few
// small reads, no per-node work, so we can spot a too-dense box before loading
// it. Returns 0 when the file has no index or the box is outside it.
static uint32_t rd03BoxCount(File &f, uint32_t nCnt, uint16_t gridN,
                             double gMinLat, double gMaxLat, double gMinLon, double gMaxLon,
                             double lat1, double lon1, double lat2, double lon2, double pad) {
  if (gridN == 0 || gridN > 1024 || !f) return 0;
  double cosMid = cos(geo::d2r((lat1 + lat2) * 0.5));
  double halfD = geo::distM(lat1, lon1, lat2, lon2) * 0.5 + pad;
  double dLat = halfD / 111320.0;
  double dLon = halfD / (111320.0 * fmax(0.05, cosMid));
  double la0 = fmax(gMinLat, fmin(lat1, lat2) - dLat), la1 = fmin(gMaxLat, fmax(lat1, lat2) + dLat);
  double lo0 = fmax(gMinLon, fmin(lon1, lon2) - dLon), lo1 = fmin(gMaxLon, fmax(lon1, lon2) + dLon);
  double laSpan = gMaxLat - gMinLat, loSpan = gMaxLon - gMinLon;
  if (la0 > la1 || lo0 > lo1 || laSpan <= 0 || loSpan <= 0) return 0;
  int gx0 = (int)floor((lo0 - gMinLon) / loSpan * gridN);
  int gx1 = (int)floor((lo1 - gMinLon) / loSpan * gridN);
  int gy0 = (int)floor((la0 - gMinLat) / laSpan * gridN);
  int gy1 = (int)floor((la1 - gMinLat) / laSpan * gridN);
  if (gx0 < 0) gx0 = 0;
  if (gy0 < 0) gy0 = 0;
  if (gx1 >= gridN) gx1 = gridN - 1;
  if (gy1 >= gridN) gy1 = gridN - 1;
  int need = gx1 - gx0 + 2;
  if (need < 2 || need > 1025) return 0;
  static uint32_t row[1026];
  // Count the part of each grid cell that is inside the box, not the whole
  // cell. Country packs use a coarse grid (2 km cells), so a small box can
  // touch cells far outside it; counting whole cells there made normal short
  // legs look 'too dense' and pushed them to the main-road fallback.
  double cellLa = laSpan / gridN, cellLo = loSpan / gridN;
  double total = 0.0;
  for (int gy = gy0; gy <= gy1; gy++) {
    uint32_t roff = 32 + (uint32_t)(gy * gridN + gx0) * 4;
    if (!f.seek(roff) || f.read((uint8_t *)row, need * 4) != need * 4) break;
    double cy0 = gMinLat + gy * cellLa, cy1 = cy0 + cellLa;
    double oy = fmin(la1, cy1) - fmax(la0, cy0);
    if (oy <= 0.0) continue;
    double fy = oy / cellLa;
    for (int gx = gx0; gx <= gx1; gx++) {
      uint32_t a = row[gx - gx0], b = row[gx - gx0 + 1];
      if (b > nCnt) b = nCnt;
      if (b <= a) continue;
      double cx0 = gMinLon + gx * cellLo, cx1 = cx0 + cellLo;
      double ox = fmin(lo1, cx1) - fmax(lo0, cx0);
      if (ox <= 0.0) continue;
      total += (double)(b - a) * fy * (ox / cellLo);
    }
  }
  if (total >= 4000000000.0) return 4000000000u;
  return (uint32_t)(total + 0.5);
}

static bool aStarSegBox(File &f, uint32_t nCnt, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &out, double &outM, double snapMargin,
                        bool indexed, uint32_t nodeBase, uint32_t eBase, uint16_t gridN,
                        double gMinLat, double gMaxLat, double gMinLon, double gMaxLon, double boxPad, bool forwardOnlyTier,
                        bool *outThinned = nullptr) {
  if (!f || nCnt == 0 || nCnt > 40000000 || (!indexed && nCnt > 500000)) { routeFailReason = "Bad road header"; return false; }
  out.clear();
  if (outThinned) *outThinned = false;
  static EdgeCacheBlk g_eblk[EDGE_CACHE_BLOCKS];
  for (int i = 0; i < EDGE_CACHE_BLOCKS; i++) g_eblk[i].blk = 0xFFFFFFFFu;
  // Keep the route work out of the stack. These buffers live in .bss.
  static uint32_t g_rowBuf[513];
  static uint16_t g_pathBuf[2048];  // 30 km coarse piece can pass many nodes
  static RoadEdge g_eb[16];
  static SnapCand g_gc[32];
  // Road class of the edge into each search node (forward half, then backward
  // half for drive). Used for per-road-class car ETA speed. 2 x 3000 bytes.
  static uint8_t g_cls[6002];
  // Clear the class array at the start of every search. Seeds do not have an
  // incoming road edge, so their class must be 0 (unknown), not a class left
  // by a previous search on another road.
  memset(g_cls, 0, sizeof(g_cls));
  // Walk ignores one-way bits, so its forward graph has both directions and it
  // needs NO reverse table. Cycle and Drive follow one-way roads, so they need
  // a reverse table for the backward search.
  // Heuristics are computed on the fly, so there are no per-node h arrays.
  // locG is reused as the node-selection score while loading nodes.
  int maxLoc = routeNodeBudget();
  bool thinned = false;  // the box held more nodes than the search can keep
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
    // Always keep the road nodes at both ends when the box has to be thinned.
    // Without this a low-memory budget fills with mid-route nodes that sit on
    // the straight line, drops the nodes nearest the start and goal, and the
    // route then snaps to a far-away road or falls back to a straight line.
    double endD = fmin(geo::distM(lat1, lon1, nd.lat, nd.lon), geo::distM(lat2, lon2, nd.lat, nd.lon));
    if (endD <= 150.0) score = (float)(endD * 0.1);
    else score = 50.0f + fmin(score, 65400.0f);
    if (nd.pad != 0 && !(nd.pad & modeNodeBit())) return;
    uint16_t sc = score >= 65534.0f ? 65534 : (uint16_t)lroundf(score);
    if (locCnt >= maxLoc) thinned = true;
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
    routeFailReason = "No roads here: use O-NAV Sync";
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
  if (etaMode >= 1) revOff = (uint32_t *)malloc(sizeof(uint32_t) * (nLoc + 1));
  if (!locParent || !locParentB || !locGB || !locHeapB || !locHeapPosB || (etaMode >= 1 && !revOff)) {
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
  // Read edges through the 512-byte block cache. A miss reads a whole block
  // (64 edges) from SD, which costs about the same as one small read.
  auto readEdges = [&](uint32_t edgeIdx, RoadEdge *dst, uint16_t n) -> bool {
    uint16_t done = 0;
    while (done < n) {
      uint32_t at = edgeIdx + done;
      uint32_t blk = at / EDGE_BLK_EDGES;
      uint32_t inBlk = at % EDGE_BLK_EDGES;
      uint32_t take = (uint32_t)(n - done);
      if (take > (uint32_t)EDGE_BLK_EDGES - inBlk) take = (uint32_t)EDGE_BLK_EDGES - inBlk;
      int slot = (int)(((blk * 2654435761u) >> 28) & (EDGE_CACHE_BLOCKS - 1));
      EdgeCacheBlk &cb = g_eblk[slot];
      if (cb.blk != blk) {
        if (!f.seek(eBase + blk * (EDGE_BLK_EDGES * ESZ))) { cb.blk = 0xFFFFFFFFu; return false; }
        int got = f.read((uint8_t *)cb.e, EDGE_BLK_EDGES * sizeof(RoadEdge));
        if (got < (int)((inBlk + take) * sizeof(RoadEdge))) { cb.blk = 0xFFFFFFFFu; return false; }
        cb.blk = blk;
      }
      memcpy(dst + done, cb.e + inBlk, take * sizeof(RoadEdge));
      done += (uint16_t)take;
    }
    return true;
  };
  // Read one chunk (up to 16 edges) of a node's edge list.
  auto loadChunk = [&](int u, uint16_t done, RoadEdge *dst) -> uint16_t {
    uint16_t edgeCnt = locNodes[u].edgeCnt;
    if (done >= edgeCnt) return 0;
    uint16_t want = min((uint16_t)16, (uint16_t)(edgeCnt - done));
    if (!readEdges(locNodes[u].edgeOff + done, dst, want)) return 0;
    return want;
  };

  bool ok = false;
  {
    // Snap Start and Goal perpendicularly onto the closest road SEGMENT (not just intersections!)
    int sA = -1, sB = -1, gA = -1, gB = -1;
    // Bit 0 means A->B is allowed; bit 1 means B->A is allowed.
    // A snapped point on a one-way segment can only connect to one endpoint.
    uint8_t sDir = 0, gDir = 0;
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
    // This is only a fallback: a node can sit on a road this mode cannot use
    // (closed to cars, or a one-way against the route), so the segment scan
    // below finds the closest ALLOWED road and beats the nearest node even
    // when that node is a little closer.
    int nbS = -1, nbG = -1;
    double nb1 = 1e18, nb2 = 1e18;
    for (int i = 0; i < locCnt; i++) {
      double d1 = geo::distM(lat1, lon1, locNodes[i].lat, locNodes[i].lon);
      if (d1 < nb1) { nb1 = d1; nbS = i; }
      double d2 = geo::distM(lat2, lon2, locNodes[i].lat, locNodes[i].lon);
      if (d2 < nb2) { nb2 = d2; nbG = i; }
    }
    best1 = 1e18; best2 = 1e18;
    // Only check segments near the nearest node. A road edge is shorter than
    // snapMargin (450 m streets, 1200 m main roads, 6000 m coarse long-road
    // tier), so an edge that passes closer than the nearest node must touch a
    // node in this range.
    double snapMax = snapMargin > 1200.0 ? snapMargin : 2500.0;
    double snapRadS = nb1 + snapMargin, snapRadG = nb2 + snapMargin;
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
          if (j < 0) continue;
          // Do not skip the reversed copy (j <= i): a one-way street keeps
          // its allowed direction on one of the two nodes only. Skipping the
          // higher-index copy made that direction invisible to snapping, so
          // a goal on a one-way street stayed on the nearest node (which may
          // have no allowed edge at all) and the route failed.
          if (!edgeAllowed(eb[k].pad, etaMode)) continue;
          double plat, plon, pd;
          if (chkS) {
            closestPtOnSeg(lat1, lon1, locNodes[i].lat, locNodes[i].lon, locNodes[j].lat, locNodes[j].lon, plat, plon, pd);
            if (pd < best1 - 0.01) { best1 = pd; sA = i; sB = j; sDir = 1; sLat = plat; sLon = plon; }
            else if (fabs(pd - best1) <= 0.01 && ((sA == i && sB == j) || (sA == j && sB == i))) sDir |= (sA == i ? 1 : 2);
          }
          if (chkG) {
            closestPtOnSeg(lat2, lon2, locNodes[i].lat, locNodes[i].lon, locNodes[j].lat, locNodes[j].lon, plat, plon, pd);
            if (pd < best2 - 0.01) { best2 = pd; gA = i; gB = j; gDir = 1; gLat = plat; gLon = plon; gBestCls = (uint8_t)roadClass(eb[k].pad); }
            else if (fabs(pd - best2) <= 0.01 && ((gA == i && gB == j) || (gA == j && gB == i))) gDir |= (gA == i ? 1 : 2);
            if (multiGoal && pd <= best2 + 20.0) {
              // Both directions of a two-way street give the same segment:
              // add it once.
              bool dup = false;
              for (int q = 0; q < gcN; q++)
                if ((gc[q].a == i && gc[q].b == j) || (gc[q].a == j && gc[q].b == i)) { dup = true; break; }
              if (dup) continue;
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
    // Fallback to the nearest node only when no allowed segment was found.
    if (sA < 0 && nbS >= 0) {
      sA = sB = nbS; best1 = nb1;
      sDir = 3;
      sLat = locNodes[nbS].lat; sLon = locNodes[nbS].lon;
    }
    if (gA < 0 && nbG >= 0) {
      gA = gB = nbG; best2 = nb2;
      gDir = 3;
      gLat = locNodes[nbG].lat; gLon = locNodes[nbG].lon; gBestCls = 0;
    }

    if (multiGoal) {
      int w = 0;
      for (int c = 0; c < gcN; c++) if (gc[c].dist <= best2 + 20.5) gc[w++] = gc[c];
      gcN = w;
      if (gcN == 0 && gA >= 0) { gc[0] = {gA, gB, (float)gLat, (float)gLon, (float)best2, gBestCls}; gcN = 1; }
    }

    bool sameSnapSegment = (sA == gA && sB == gB) || (sA == gB && sB == gA);
    bool directSameSegment = false;
    if (sameSnapSegment) {
      int a = sA, b = sB;
      bool canAB = (sDir & 1) != 0, canBA = (sDir & 2) != 0;
      bool goalFromA = (gA == a) ? ((gDir & 1) != 0) : ((gDir & 2) != 0);
      bool goalFromB = (gA == b) ? ((gDir & 1) != 0) : ((gDir & 2) != 0);
      double dsA = geo::distM(sLat, sLon, locNodes[a].lat, locNodes[a].lon);
      double dgA = geo::distM(gLat, gLon, locNodes[a].lat, locNodes[a].lon);
      if (sA == sB) {
        // A node fallback may use a neighboring segment directly only when
        // that segment permits travel from the node toward the snapped goal.
        directSameSegment = (gA == gB) ||
                            (gA == sA && (gDir & 1)) ||
                            (gB == sA && (gDir & 2));
      } else {
        directSameSegment = (canAB && goalFromA && dsA <= dgA) ||
                            (canBA && goalFromB && dsA >= dgA);
      }
    }
    if (sA < 0 || best1 > snapMax) routeFailReason = "No road at start: use Sync";
    else if (gA < 0) routeFailReason = "No road to end: use Sync";
    else if (sameSnapSegment && directSameSegment) {
      // Both points snapped onto the exact same street segment!
      out.push_back({(float)sLat, (float)sLon, 0});
      out.push_back({(float)gLat, (float)gLon, 0});
      outM = best1 + best2 + geo::distM(sLat, sLon, gLat, gLon);
      ok = true;
    } else {
      // Cycle and Drive: build reverse adjacency for backward search. Only
      // allowed forward edges are added, so they cannot go the wrong way on a
      // one-way road in reverse. Walk ignores one-way bits and its forward
      // graph already has both directions, so it needs no table.
      // Drive short leg: try a forward-only search first. It needs no reverse
      // table and no backward frontier, so it saves RAM and SD reads. If it
      // fails, the full bidirectional search below still runs.
      // Junction level for voice prompts: 1 = any graph node with more than
      // 2 edges (used to find turns), 2 = a real road junction (3 or more
      // allowed road-class edges). A footpath crossing or a bend stays at 1.
      // Bit 8 marks a split: another way leaves this node in a forward
      // direction. A merge/join has no such way, so it must not say "keep
      // left/right at the fork" when the route just follows the joined path.
      // Bit 16 marks an island node: the only forward way off the route is a
      // short loop that joins the route again (a splitter island or a lane
      // split). It is not a fork, so the voice must not prompt there, and the
      // angle window can look across it to the real road geometry.
      // ahead[] holds the next route nodes (ahead[0] is the next one), so the
      // loop test can stop when the other way reaches the route again.
      auto nodeXing = [&](int li, int prevN, int nextN, const int *ahead, int aheadN,
                          int inCls, int outCls) -> uint8_t {
        if (locNodes[li].edgeCnt <= 2) return 0;
        int road = 0;
        bool hasMain = false, hasRoad = false;
        uint16_t ecnt = locNodes[li].edgeCnt, done = 0;
        RoadEdge xeb[16];
        bool split = false, island = false;
        bool roadL = false, roadR = false;  // road edges on both sides of the route
        double inx = 0.0, iny = 0.0, inl = 0.0;
        if (prevN >= 0) {
          inx = (locNodes[li].lon - locNodes[prevN].lon) * cosMid;
          iny = locNodes[li].lat - locNodes[prevN].lat;
          inl = sqrt(inx * inx + iny * iny);
        }
        // Direction of the route leaving this node (the first route node at
        // least 8 m ahead, or the last one). Used to tell whether another
        // footpath leaves on the left or the right of the way the route goes
        // ("take the middle footpath" at a fork with a path on each side).
        double outx = 0.0, outy = 0.0, outl = 0.0;
        for (int a = 0; a < aheadN; a++) {
          int nn = ahead[a];
          double ox = (locNodes[nn].lon - locNodes[li].lon) * cosMid;
          double oy = locNodes[nn].lat - locNodes[li].lat;
          double ol = sqrt(ox * ox + oy * oy);
          if (ol >= 8.0 || a == aheadN - 1) { outx = ox; outy = oy; outl = ol; break; }
        }
        bool pathL = false, pathR = false;
        while (done < ecnt && !(road >= 3 && etaMode == 2)) {
          uint16_t ec = loadChunk(li, done, xeb);
          if (!ec) break;
          done += ec;
          for (uint16_t k = 0; k < ec; k++) {
            uint16_t fl = xeb[k].pad;
            int cls = roadClass(fl);
            if (ecnt > 2 && inl > 1e-9 && nextN >= 0) {
              int nn = findLocal(xeb[k].to);
              if (nn >= 0 && nn != prevN && nn != nextN) {
                double ox = (locNodes[nn].lon - locNodes[li].lon) * cosMid;
                double oy = locNodes[nn].lat - locNodes[li].lat;
                double ol = sqrt(ox * ox + oy * oy);
                // Head-on fork: the other way is ahead (within 70 deg of
                // travel) and on the other side of our line from the edge
                // the route takes next. Also count a same-side fork when the
                // route itself bends away by 10 deg or more (an angled fork).
                if (ol > 1e-9 && (inx * ox + iny * oy) / (inl * ol) > 0.342) {
                  double ax = (locNodes[nextN].lon - locNodes[li].lon) * cosMid;
                  double ay = locNodes[nextN].lat - locNodes[li].lat;
                  double al = sqrt(ax * ax + ay * ay);
                  double cosRoute = (al > 1e-9) ? (inx * ax + iny * ay) / (inl * al) : 1.0;
                  double cNext = inx * ay - iny * ax;
                  double cOther = inx * oy - iny * ox;
                  if (cNext * cOther <= 0.0 || cosRoute < 0.985) {
                    // A wrong-way one-way edge is the oncoming carriageway of
                    // a split road, not a choice for a walker. Ignore it. The
                    // same goes for an edge this mode cannot travel.
                    if (!(fl & 0x100) && edgeAllowed(fl, etaMode)) {
                      // Short-loop test: follow the other way up to 60 m. If it
                      // reaches a route node ahead, it is an island (splitter
                      // island, lane split, small loop), not a real fork.
                      bool hit = false;
                      int d0 = xeb[k].distM;
                      for (int a = 0; a < aheadN && !hit; a++)
                        if (nn == ahead[a]) hit = true;
                      if (!hit && d0 <= 60) {
                        uint16_t qn[24]; uint16_t qd[24];
                        int qh = 0, qt = 0;
                        qn[qt] = (uint16_t)nn; qd[qt] = (uint16_t)d0; qt++;
                        while (qh < qt && !hit) {
                          int u = qn[qh], du = qd[qh]; qh++;
                          RoadEdge ueb[16];
                          uint16_t ucnt = locNodes[u].edgeCnt, udone = 0;
                          while (udone < ucnt && !hit) {
                            uint16_t ue = loadChunk(u, udone, ueb);
                            if (!ue) break;
                            udone += ue;
                            for (uint16_t m = 0; m < ue; m++) {
                              if (ueb[m].pad & 0x100) continue;
                              if (!edgeAllowed(ueb[m].pad, etaMode)) continue;
                              int v = findLocal(ueb[m].to);
                              if (v < 0 || v == li) continue;
                              int nd = du + ueb[m].distM;
                              if (nd > 60) continue;
                              bool seen = false;
                              for (int q = 0; q < qt; q++) if (qn[q] == v) { seen = true; break; }
                              if (seen) continue;
                              for (int a = 0; a < aheadN; a++) if (v == ahead[a]) hit = true;
                              if (hit) break;
                              if (qt < 24) { qn[qt] = (uint16_t)v; qd[qt] = (uint16_t)nd; qt++; }
                            }
                          }
                        }
                      }
                      if (hit) island = true; else split = true;
                    }
                  }
                }
              }
            }
            // Footpath on the left or right of the way the route leaves this
            // node: at a path fork with branches on both sides the route is
            // the middle footpath. A walk from a street into a path fork
            // also counts (inCls 1..3, outCls 4/5).
            if ((cls == 4 || cls == 5) && inCls >= 1 && outCls >= 4 && outl > 1e-9 &&
                !(fl & 0x100) && edgeAllowed(fl, etaMode)) {
              int nn = findLocal(xeb[k].to);
              if (nn >= 0 && nn != prevN && nn != nextN) {
                double vx = (locNodes[nn].lon - locNodes[li].lon) * cosMid;
                double vy = locNodes[nn].lat - locNodes[li].lat;
                double vl = sqrt(vx * vx + vy * vy);
                if (vl > 1e-9 && (outx * vx + outy * vy) / (outl * vl) > 0.17) {
                  double cr2 = (outx * vy - outy * vx) / (outl * vl);
                  if (cr2 > 0.12) pathL = true;
                  else if (cr2 < -0.12) pathR = true;
                }
              }
            }
            if (cls < 1 || cls > 3) continue;
            // Crossing geometry: a road that crosses the route has its edges
            // on BOTH sides of the route line. A road on one side only (a
            // side street mouth, a driveway, a street running beside the
            // pavement) is not a crossing.
            if (cls == 2 || cls == 3) {
              int nn = findLocal(xeb[k].to);
              if (nn >= 0 && inl > 1e-9 && nn != prevN && nn != nextN) {
                double ox = (locNodes[nn].lon - locNodes[li].lon) * cosMid;
                double oy = locNodes[nn].lat - locNodes[li].lat;
                double ol = sqrt(ox * ox + oy * oy);
                if (ol > 1e-9) {
                  double cr = (inx * oy - iny * ox) / (inl * ol);
                  if (cr > 0.05) roadL = true;
                  else if (cr < -0.05) roadR = true;
                }
              }
            }
            // Count streets at a junction by class, not by travel direction:
            // a one-way street is still a road at the junction.
            if (etaMode == 2) { if (fl & 0x200) continue; }
            else if (cls == 1) continue;
            if (cls == 2) hasMain = true;
            if (cls >= 2) hasRoad = true;
            road++;
          }
        }
        uint8_t v = road >= 3 ? 2 : 1;
        // A road that passes through a path node can be a crossing. Count both
        // main roads and residential/local streets (class 2 and 3): a walker
        // still crosses local streets. The road must lie on both sides of the
        // route (geometry), so a side road mouth or a road beside the pavement
        // is not a crossing. A route on a path (class 4/5) across any road is
        // a crossing; a route that stays on a local street (class 3) across a
        // main road is also a crossing.
        bool geomCross = roadL && roadR;
        bool pathCross = inCls >= 4 && outCls >= 4;
        bool roadCross = hasMain && inCls == 3 && outCls == 3;
        if (etaMode <= 1 && hasRoad && road >= 2 && ecnt >= 3 && geomCross &&
            (pathCross || roadCross)) v |= 4;
        if (split) v |= 8;
        else if (island) v |= 0x10;
        if (pathL) v |= 0x20;
        if (pathR) v |= 0x40;
        return v;
      };
      // Long coarse-tier Drive legs may still try a forward-only search first.
      // Short city legs always use the bidirectional search below: on dense
      // streets and one-way systems a forward-only run explores the whole box
      // (and often fails), then the bidirectional run repeats the work.
      bool longFwd = etaMode == 2 && forwardOnlyTier;
      if (etaMode == 2 && !ok && longFwd && gA >= 0) {
        for (int i = 0; i < locCnt; i++) { locG[i] = 65535; locParent[i] = -1; locHeapPos[i] = -1; }
        int hN = 0;
        const double DEG_M = 111195.0;
        auto fDist = [&](int node, double tLat, double tLon) -> float {
          double dx = (locNodes[node].lon - tLon) * cosMid * DEG_M;
          double dy = (locNodes[node].lat - tLat) * DEG_M;
          return (float)sqrt(dx * dx + dy * dy);
        };
        float fHw = longFwd ? 1.05f : 1.0f;  // coarse long roads: a little greedy
        auto fKey = [&](int node) -> float { return (float)locG[node] + fHw * fDist(node, gLat, gLon); };
        auto fTurn = [&](int prev, int u, int next) -> float {
          if (prev < 0 || next < 0) return 0.0f;
          double ax = (locNodes[u].lon - locNodes[prev].lon) * cosMid, ay = locNodes[u].lat - locNodes[prev].lat;
          double bx = (locNodes[next].lon - locNodes[u].lon) * cosMid, by = locNodes[next].lat - locNodes[u].lat;
          double al = sqrt(ax * ax + ay * ay), bl = sqrt(bx * bx + by * by);
          if (al <= 1e-9 || bl <= 1e-9) return 0.0f;
          double cs = (ax * bx + ay * by) / (al * bl);
          if (cs >= 0.866) return 0.0f;
          return 15.0f * (float)((1.0 - cs) * 0.5);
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
        if (sA == sB || (sDir & 2)) fSeed(sA, (float)geo::distM(lat1, lon1, locNodes[sA].lat, locNodes[sA].lon));
        if (sA != sB && (sDir & 1)) fSeed(sB, (float)geo::distM(lat1, lon1, locNodes[sB].lat, locNodes[sB].lon));
        int reached = -1, fIter = 0;
        while (hN > 0) {
          int u = locHeap[0];
          hN--;
          if (hN > 0) { locHeap[0] = locHeap[hN]; locHeapPos[locHeap[0]] = 0; fDown(0); }
          locHeapPos[u] = -2;
          if ((u == gA && (gA == gB || (gDir & 1))) || (u == gB && gA != gB && (gDir & 2))) { reached = u; break; }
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
            int prevN = (i + 1 < pCnt) ? (int)g_pathBuf[i + 1] : -1;
            int nextN = (i > 0) ? (int)g_pathBuf[i - 1] : -1;
            int ahead[10]; int an = 0;
            for (int q = i - 1; q >= 0 && an < 10; q--) ahead[an++] = (int)g_pathBuf[q];
            out.push_back({locNodes[g_pathBuf[i]].lat, locNodes[g_pathBuf[i]].lon,
                           nodeXing(g_pathBuf[i], prevN, nextN, ahead, an, (int)c,
                                    (i > 0) ? (int)g_cls[g_pathBuf[i - 1]] : 0), c});
          }
          uint8_t lastCls = pCnt > 0 ? g_cls[g_pathBuf[0]] : 0;
          out.push_back({(float)gLat, (float)gLon, 0, lastCls});
          cleanRoutePts(out);
          outM = 0;
          for (size_t oi = 1; oi < out.size(); oi++) outM += geo::distM(out[oi - 1].lat, out[oi - 1].lon, out[oi].lat, out[oi].lon);
          ok = true;
        }
      }
      if (etaMode >= 1 && !ok && !forwardOnlyTier) {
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

      // Bidirectional Dijkstra. The reverse frontier uses explicit reverse
      // adjacency for one-way roads. Two passes: exact snap, then relaxed.
      int meetNode = -1;
      float meetCost = 1e30f;
      bool tightSeed = snapMargin < 500.0;  // detailed streets: keep the fallback tight
      int16_t *heapArr[2] = {locHeap, locHeapB};
      int16_t *posArr[2] = {locHeapPos, locHeapPosB};
      uint16_t *gArr[2] = {locG, locGB};
      // Heap position also holds the node state: -1 = new, -2 = closed,
      // 0.. = open. This saves two byte arrays (one per search side).
      int hSize[2] = {0, 0};
      // A* heuristic: straight-line distance to the other end of the leg.
      // Edge cost is never less than its length, so this lower bound is
      // admissible. Key by g + h and stop when both open frontiers reach the
      // best meet cost, so far fewer nodes are expanded and the route stays
      // exact. The 0.95 factor keeps it safe after uint16 cost rounding.
      auto hVal = [&](int s, int node) -> float {
        const double DEG_M = 111195.0;
        double dx = (locNodes[node].lon - (s == 0 ? lon2 : lon1)) * cosMid;
        double dy = locNodes[node].lat - (s == 0 ? lat2 : lat1);
        return 0.95f * (float)sqrt(dx * dx + dy * dy) * (float)DEG_M;
      };
      // Heaps are ordered by A* key (path cost + lower-bound distance).
      auto keyVal = [&](int s, int node) -> float {
        return (float)gArr[s][node] + hVal(s, node);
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
      // Push an improved node back into the heap. A node already in the heap
      // moves up; a closed node can be reopened if a cheaper path is found.
      auto hReopen = [&](int s, int v) {
        int16_t p = posArr[s][v];
        if (p >= 0) { hUp(s, p); return; }
        posArr[s][v] = -1;
        hPushNew(s, v);
      };
      // Stop a walk route from hopping between a road and the parallel
      // footpath line. 10 m is enough to remove short road/pavement jumps
      // and back without forcing a long detour: a real one-time change of
      // surface still costs less than walking around the block.
      auto classSwitchM = [&](int inCls, int outCls) -> float {
        return (etaMode == 0 && ((inCls == 5) != (outCls == 5))) ? 10.0f : 0.0f;
      };
      // Pass 1 starts the forward side from every node within 150 m (detailed
      // streets), but seeds the backward side from the same goal nodes as
      // pass 0. If the backward side reached no new node in pass 0, it will do
      // the same in pass 1 (the goal cannot be entered by any allowed edge),
      // so pass 1 can be skipped. Same result, less work.
      bool skipPass1 = false;
      for (int pass = 0; pass < 2 && !ok && !forwardOnlyTier; pass++) {
        if (pass == 1 && skipPass1) break;
        bool bwdMoved = false;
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
          // Meet when BOTH searches have reached v, open or already closed.
          // The old test required both to be open (heap pos >= 0). A closed
          // node has heap pos -2, so a node closed by one side was never a
          // meet, and the searches could pass each other and miss the join.
          if (locG[v] == 65535 || locGB[v] == 65535) return;
          float c = (float)locG[v] + (float)locGB[v];
          if (etaMode == 0 && locParent[v] >= 0 && locParentB[v] >= 0)
            c += classSwitchM(g_cls[v], g_cls[nLoc + v]);
          if (c < meetCost) { meetCost = c; meetNode = v; }
        };
        if (pass == 0) {
          if (sA == sB || (sDir & 2)) seedSide(0, sA, (float)geo::distM(lat1, lon1, locNodes[sA].lat, locNodes[sA].lon));
          if (sA != sB && (sDir & 1)) seedSide(0, sB, (float)geo::distM(lat1, lon1, locNodes[sB].lat, locNodes[sB].lon));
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
            if (gA == gB || (gDir & 1)) seedSide(1, gA, (float)geo::distM(lat2, lon2, locNodes[gA].lat, locNodes[gA].lon));
            if (gA != gB && (gDir & 2)) seedSide(1, gB, (float)geo::distM(lat2, lon2, locNodes[gB].lat, locNodes[gB].lon));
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
            if (gA == gB || (gDir & 1)) seedSide(1, gA, (float)geo::distM(lat2, lon2, locNodes[gA].lat, locNodes[gA].lon));
            if (gA != gB && (gDir & 2)) seedSide(1, gB, (float)geo::distM(lat2, lon2, locNodes[gB].lat, locNodes[gB].lon));
          }
        }
        for (int i = 0; i < locCnt; i++) considerMeet(i);
        int iter = 0;
        while (hSize[0] > 0 || hSize[1] > 0) {
          if (meetCost < 1e29f) {
            // A* keys are lower bounds on any path through each open node.
            // When both open frontiers reach the best meet cost, no shorter
            // path exists.
            float tf = hSize[0] > 0 ? keyVal(0, heapArr[0][0]) : 1e30f;
            float tb = hSize[1] > 0 ? keyVal(1, heapArr[1][0]) : 1e30f;
            if (tf >= meetCost && tb >= meetCost) break;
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
                if (v < 0) continue;
                if (locNodes[v].edgeCnt <= 1) continue;  // dead end: only a seed can be here
                if (!edgeAllowed(eb[i].pad, etaMode)) continue;
                int outCls = roadClass(eb[i].pad);
                float ng = (float)locG[u] + edgeCostM(eb[i].pad, eb[i].distM, etaMode) +
                           ((locParent[u] >= 0) ? classSwitchM(g_cls[u], outCls) : 0.0f);
                if (ng < (float)locG[v] && ng < 65534.0f) {
                  locG[v] = (uint16_t)lroundf(ng); locParent[v] = (int16_t)u;
                  g_cls[v] = (uint8_t)outCls;
                  hReopen(0, v);
                  considerMeet(v);
                }
              }
            }
          } else if (etaMode >= 1) {
            for (uint32_t ri = revOff[u]; ri < revOff[u + 1]; ri++) {
              int p = (int)(revE[ri].from & 0x1FFF);
              if (p < 0) continue;
              if (locNodes[p].edgeCnt <= 1) continue;  // dead end: only a seed can be here
              float ng = (float)locGB[u] + (float)revE[ri].cost;
              if (ng < (float)locGB[p] && ng < 65534.0f) {
                locGB[p] = (uint16_t)lroundf(ng); locParentB[p] = (int16_t)u;
                g_cls[nLoc + p] = (uint8_t)(revE[ri].from >> 13);
                bwdMoved = true;
                hReopen(1, p);
                considerMeet(p);
              }
            }
          } else {
            // Walk: the forward graph has both directions, so outgoing
            // edges from u are also valid predecessors p -> u.
            uint16_t edgeCnt = locNodes[u].edgeCnt;
            for (uint16_t done = 0; done < edgeCnt;) {
              uint16_t ec = loadChunk(u, done, eb);
              if (!ec) break;
              done += ec;
              for (uint16_t i = 0; i < ec; i++) {
                if (!edgeAllowed(eb[i].pad, etaMode)) continue;
                int p = findLocal(eb[i].to);
                if (p < 0) continue;
                if (locNodes[p].edgeCnt <= 1) continue;  // dead end: only a seed can be here
                int inCls = roadClass(eb[i].pad);
                float ng = (float)locGB[u] + edgeCostM(eb[i].pad, eb[i].distM, etaMode) +
                           ((locParentB[u] >= 0) ? classSwitchM(inCls, g_cls[nLoc + u]) : 0.0f);
                if (ng < (float)locGB[p] && ng < 65534.0f) {
                  locGB[p] = (uint16_t)lroundf(ng); locParentB[p] = (int16_t)u;
                  g_cls[nLoc + p] = (uint8_t)inCls;
                  bwdMoved = true;
                  hReopen(1, p);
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
        if (!ok && pass == 0 && tightSeed && !bwdMoved) skipPass1 = true;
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
        for (int i = pCnt - 1; i >= 0; i--) {
          int prevN = (i + 1 < pCnt) ? (int)g_pathBuf[i + 1] : -1;
          // The meet node is the last point of the forward half, but the route
          // continues on the backward half. Without that next node its own
          // onward edge looked like another way ahead and set the "fork" bit.
          int nextN = (i > 0) ? (int)g_pathBuf[i - 1] : (int)locParentB[meetNode];
          int ahead[10]; int an = 0;
          for (int q = i - 1; q >= 0 && an < 10; q--) ahead[an++] = (int)g_pathBuf[q];
          int bq = (int)locParentB[meetNode];
          while (bq >= 0 && an < 10) { ahead[an++] = bq; bq = (int)locParentB[bq]; }
          int outC = (i > 0) ? (int)g_cls[g_pathBuf[i - 1]]
                             : ((locParentB[meetNode] >= 0) ? (int)g_cls[nLoc + meetNode] : 0);
          out.push_back({locNodes[g_pathBuf[i]].lat, locNodes[g_pathBuf[i]].lon,
                         nodeXing(g_pathBuf[i], prevN, nextN, ahead, an, (int)g_cls[g_pathBuf[i]], outC),
                         g_cls[g_pathBuf[i]]});
        }
        int lastB = meetNode;
        cur = locParentB[meetNode];
        int bCnt = 0;
        while (cur >= 0 && bCnt < 2048) {
          uint8_t bc = g_cls[nLoc + lastB];
          int nextB = locParentB[cur];
          int ahead[10]; int an = 0;
          for (int bq = nextB; bq >= 0 && an < 10; bq = (int)locParentB[bq]) ahead[an++] = bq;
          out.push_back({locNodes[cur].lat, locNodes[cur].lon,
                         nodeXing(cur, lastB, nextB, ahead, an, (int)bc, (int)g_cls[nLoc + cur]), bc});
          lastB = cur; cur = nextB; bCnt++;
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
        routeFailReason = "No road route: use O-NAV Sync";
      }
    }
  }
  free(revE);
  free(revOff);
  free(locNodes); free(locParent); free(locParentB); free(locG); free(locGB);
  free(locHeap); free(locHeapB); free(locHeapPos); free(locHeapPosB);
  if (outThinned) *outThinned = thinned;
  return ok;
}

// Route box and retry policy. Short detailed-street legs start in a tight box
// around the two points, so fewer nodes are read from SD and the search is
// faster. If the tight box has no connected road (e.g. a detour around a
// river or one-way streets), it retries once with the old full box.
// Last-resort flag: deeper splitting and relaxed dense-box checks.
// Used only after every normal routing try failed, so hard places compute
// longer instead of falling back to a straight line.
static bool routeHardMode = false;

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
  // Too-dense box: stop before loading any node. A bigger box is even denser,
  // so the caller gets a fast 'no' and cuts the leg in smaller pieces.
  if (!routeHardMode && indexed && rd03BoxCount(f, nCnt, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon,
                              lat1, lon1, lat2, lon2, pad) > (uint32_t)routeNodeBudget() * (routeNodeBudget() < 800 ? 8u : DENSE_BOX_LIMIT)) {
    routeFailReason = "Too dense";
    return false;
  }
  bool thinned = false;
  bool ok = aStarSegBox(f, nCnt, lat1, lon1, lat2, lon2, out, outM, snapMargin,
                        indexed, nodeBase, eBase, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon, pad, false, &thinned);
  // A wider box only helps when the tight box was fully loaded. When nodes
  // were dropped for space, a wider box drops even more, so skip that retry.
  if (!ok && !thinned && pad + 1.0 < fullPad) {
    out.clear(); outM = 0;
    ok = aStarSegBox(f, nCnt, lat1, lon1, lat2, lon2, out, outM, snapMargin,
                     indexed, nodeBase, eBase, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon, fullPad, false);
  }
  return ok;
}


// Long legs are split into <= 3 km chunks so the A* node budget is enough
// for every chunk. Detailed streets (hi) get one try per chunk; major roads
// (lo) are the fast fallback if a dense box has no connected route.
static bool tryRouteFile(const char *p1, const char *p2, const char *p3, double maxDistM, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm);
static const char *resolveRoadPath(const char *p1, const char *p2, const char *p3, const char *tier, double lat1, double lon1, double lat2, double lon2);

// One detailed-street piece. If the box is too dense (busy city streets) or
// has no connected road, the piece is cut in half and tried again, up to 3
// splits (about 375 m pieces). A too-dense box fails at once, before reading
// nodes, so the split is cheap. Uses an explicit stack, not recursion.
static bool routeHiChunk(double aLat, double aLon, double bLat, double bLon, std::vector<RoutePt> &sp, double &sm, int depth) {
  (void)depth;
  struct HiSeg { double aLat, aLon, bLat, bLon; int depth; };
  static HiSeg stk[16];
  // Reused buffer: same heap block every reroute, no malloc/free churn.
  static std::vector<RoutePt> cp;
  int nStk = 0;
  stk[nStk++] = {aLat, aLon, bLat, bLon, 0};
  while (nStk > 0) {
    HiSeg sg = stk[--nStk];
    cp.clear();
    double cm = 0;
    double sLat = sg.aLat, sLon = sg.aLon;
    // Start on the road where the last piece ended, so the pieces join.
    // The cut midpoint can be farther than 300 m from that point (the hi
    // snap margin is 450 m), so do not bound the distance here. Same rule
    // as routeLoChunk: a bound lets the right half snap to another street
    // and the map draws a straight line between the halves.
    if (!sp.empty()) {
      sLat = sp.back().lat; sLon = sp.back().lon;
    }
    if (tryRouteFile("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", 8000.0, sLat, sLon, sg.bLat, sg.bLon, cp, cm)) {
      if (!sp.empty() && !cp.empty()) sm += geo::distM(sp.back().lat, sp.back().lon, cp.front().lat, cp.front().lon);
      for (const auto &p : cp) sp.push_back(p);
      sm += cm;
      continue;
    }
    if (sg.depth >= (routeHardMode ? 6 : 3) || nStk + 2 > 16) return false;
    double mLat = (sg.aLat + sg.bLat) * 0.5, mLon = (sg.aLon + sg.bLon) * 0.5;
    // Push the right half first, so the left half is routed first (keeps order).
    stk[nStk++] = {mLat, mLon, sg.bLat, sg.bLon, sg.depth + 1};
    stk[nStk++] = {sg.aLat, sg.aLon, mLat, mLon, sg.depth + 1};
  }
  return true;
}

static bool routeHiBoxTooDense(double lat1, double lon1, double lat2, double lon2);

static bool routeChunkedHi(double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm, bool force = false) {
  double d = geo::distM(lat1, lon1, lat2, lon2);
  int parts = (int)ceil(d / 3000.0);
  if (parts < 1) parts = 1;
  if (!force) {
    // Dense city streets: the first chunk would be too dense. Leave it to the
    // sparse main-road graph (see calcRoute).
    double f = 1.0 / parts;
    if (routeHiBoxTooDense(lat1, lon1, lat1 + (lat2 - lat1) * f, lon1 + (lon2 - lon1) * f)) return false;
  }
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
    // A split's right half must start where the left half actually reached
    // on the road. Starting again from the geometric midpoint lets each
    // half snap to a different nearby street, and the renderer draws the gap
    // between them as a straight line.
    if (!sp.empty()) {
      sg.aLat = sp.back().lat;
      sg.aLon = sp.back().lon;
    }
    cp.clear();
    double cm = 0;
    if (tryRouteFile("/map/roads/roads_lo.bin", "/map/roads_lo.bin", "/map/roads.bin", 100000.0, sg.aLat, sg.aLon, sg.bLat, sg.bLon, cp, cm)) {
      if (!sp.empty() && !cp.empty()) sm += geo::distM(sp.back().lat, sp.back().lon, cp.front().lat, cp.front().lon);
      for (const auto &p : cp) sp.push_back(p);
      sm += cm;
      continue;
    }
    if (sg.depth >= 3) return false;
    if (nStk + 2 > 16) return false;
    double mLat = (sg.aLat + sg.bLat) * 0.5, mLon = (sg.aLon + sg.bLon) * 0.5;
    // Push right half first, so the left half is routed first (keeps order).
    stk[nStk++] = {mLat, mLon, sg.bLat, sg.bLon, sg.depth + 1};
    stk[nStk++] = {sg.aLat, sg.aLon, mLat, mLon, sg.depth + 1};
  }
  return true;
}

// Size one main-road chunk: the longest piece (up to maxM) from (lat1,lon1)
// toward (lat2,lon2) whose search box holds at most target nodes, counted
// from the RD03 grid index. Big pieces in open country mean fewer SD reads
// and fewer joins; dense city boxes shrink so no node is dropped (thinning).
// Returns 0 when the file has no index (old RD01/RD02 files).
static double loFitChunkM(File &f, uint32_t nCnt, uint16_t gridN,
                          double gMinLat, double gMaxLat, double gMinLon, double gMaxLon,
                          double lat1, double lon1, double lat2, double lon2,
                          double remainingM, double maxM, uint32_t target) {
  if (!f || gridN == 0 || nCnt == 0) return 0.0;
  double total = geo::distM(lat1, lon1, lat2, lon2);
  if (total < 1.0) return 0.0;
  double lenM = fmin(maxM, remainingM);
  for (int it = 0; it < 4; it++) {
    double frac = lenM / total;
    if (frac > 1.0) frac = 1.0;
    double tlat = lat1 + (lat2 - lat1) * frac;
    double tlon = lon1 + (lon2 - lon1) * frac;
    double pad = 900.0 + lenM * 0.15;
    if (pad > 1500.0) pad = 1500.0;
    uint32_t est = rd03BoxCount(f, nCnt, gridN, gMinLat, gMaxLat, gMinLon, gMaxLon,
                                lat1, lon1, tlat, tlon, pad);
    if (est <= target) return lenM;
    double k = sqrt((double)target / (double)est) * 0.9;
    lenM *= k;
    if (lenM < 1200.0) lenM = 1200.0;
  }
  return lenM;
}

static bool routeChunkedLo(double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm) {
  double d = geo::distM(lat1, lon1, lat2, lon2);
  // Open the main-road file once so each chunk can be sized from its grid
  // index. Each chunk search still resolves and opens its own file.
  const double MAX_CHUNK_M = 12000.0;
  const char *path = (sdOk && d > 0.0) ? resolveRoadPath("/map/roads/roads_lo.bin", "/map/roads_lo.bin", "/map/roads.bin", "lo", lat1, lon1, lat2, lon2) : nullptr;
  File lf;
  uint32_t lfN = 0; uint16_t lfGrid = 0;
  double lfA0 = 0, lfA1 = 0, lfO0 = 0, lfO1 = 0;
  if (path) {
    lf = SD.open(path, FILE_READ);
    if (lf) {
      char mg[4]; uint32_t ec = 0; uint16_t gn = 0, rs = 0;
      if (lf.read((uint8_t *)mg, 4) == 4 && !memcmp(mg, "RD03", 4) &&
          lf.read((uint8_t *)&lfN, 4) == 4 && lf.read((uint8_t *)&ec, 4) == 4 &&
          lf.read((uint8_t *)&gn, 2) == 2 && lf.read((uint8_t *)&rs, 2) == 2 &&
          lf.read((uint8_t *)&lfA0, 4) == 4 && lf.read((uint8_t *)&lfA1, 4) == 4 &&
          lf.read((uint8_t *)&lfO0, 4) == 4 && lf.read((uint8_t *)&lfO1, 4) == 4 &&
          gn >= 1 && gn <= 1024 && lfA1 > lfA0 && lfO1 > lfO0 && lfN > 0 && lfN <= 40000000)
        lfGrid = gn;
    }
  }
  bool ok = true;
  double total = d > 1.0 ? d : 1.0;
  double done = 0.0;
  double plat = lat1, plon = lon1;
  int guard = 0;
  while (ok && done < total - 0.5 && guard++ < 400) {
    double rem = total - done;
    double f0 = fmin(1.0, done / total);
    double l0Lat = lat1 + (lat2 - lat1) * f0, l0Lon = lon1 + (lon2 - lon1) * f0;
    double step = 0.0;
    // Allow the box to hold up to 3x the search budget: the search keeps the
    // nodes closest to the line. Bigger boxes mean fewer, longer chunks and
    // therefore fewer cut points where the route can zigzag. A failed piece
    // still splits in half (routeLoChunk), so a thinned box is not a dead end.
    if (lfGrid)
      step = loFitChunkM(lf, lfN, lfGrid, lfA0, lfA1, lfO0, lfO1, l0Lat, l0Lon, lat2, lon2,
                         rem, MAX_CHUNK_M, (uint32_t)routeNodeBudget() * 3u);
    if (step <= 0.0) step = fmin(rem, 4000.0);
    if (step > rem) step = rem;
    double f1 = fmin(1.0, (done + step) / total);
    double tlat = lat1 + (lat2 - lat1) * f1, tlon = lon1 + (lon2 - lon1) * f1;
    if (!routeLoChunk(plat, plon, tlat, tlon, sp, sm, 0)) { ok = false; break; }
    // The next piece must begin at the actual road endpoint. Starting at the
    // geometric cut point when the snap is farther away inserts a straight
    // connector between two unrelated road positions.
    if (!sp.empty()) { plat = sp.back().lat; plon = sp.back().lon; }
    else { plat = tlat; plon = tlon; }
    done += step;
  }
  if (lf) lf.close();
  if (!ok) { sp.clear(); sm = 0; }
  return ok;
}

static double routeLenM(const std::vector<RoutePt> &sp) {
  double m = 0;
  for (size_t i = 1; i < sp.size(); i++) m += geo::distM(sp[i - 1].lat, sp[i - 1].lon, sp[i].lat, sp[i].lon);
  return m;
}

// Remove out-and-back spikes: a short spur that goes out and comes back to
// almost the same point on the route (for example a detailed-street end
// piece that arrives along the same road the main-road route leaves on).
// A shortest path never returns to within 8 m of itself after 12 m, so any
// such loop in the first 40 points ahead is an artefact. Called once per leg.
static bool despikeRoute(std::vector<RoutePt> &p) {
  if (p.size() < 4) return false;
  bool changed = false;
  for (int pass = 0; pass < 20; pass++) {
    bool cut = false;
    size_t n = p.size();
    for (size_t i = 0; i + 2 < n && !cut; i++) {
      double d = 0.0;
      for (size_t j = i + 1; j < n && j <= i + 40; j++) {
        d += geo::distM(p[j - 1].lat, p[j - 1].lon, p[j].lat, p[j].lon);
        if (d < 12.0) continue;
        if (geo::distM(p[i].lat, p[i].lon, p[j].lat, p[j].lon) < 8.0) {
          // The point after the cut now follows p[i] directly. If the spike
          // ended on another road class than p[i], the old class of that
          // point describes the spike road, not the new incoming edge.
          bool diffCls = p[i].cls != p[j].cls && p[i].cls != 0;
          p.erase(p.begin() + (i + 1), p.begin() + (j + 1));
          if (diffCls && i + 1 < p.size()) p[i + 1].cls = p[i].cls;
          cut = true; changed = true;
          break;
        }
      }
    }
    if (!cut) break;
  }
  return changed;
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
          geo::distM(hp.front().lat, hp.front().lon, lat1, lon1) <= 60.0 &&
          geo::distM(hp.back().lat, hp.back().lon, sp[p1].lat, sp[p1].lon) <= 60.0) {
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
          geo::distM(hp.front().lat, hp.front().lon, sp[p2].lat, sp[p2].lon) <= 60.0 &&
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

// True when an RD03 road file exists and its bounding box holds both points.
static bool rd03Covers(const char *path, double lat1, double lon1, double lat2, double lon2) {
  if (!path || !sdOk || !SD.exists(path)) return false;
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  char mg[4]; uint32_t nCnt = 0, eCnt = 0; uint16_t gn = 0, rs = 0;
  float a0 = 0, a1 = 0, o0 = 0, o1 = 0;
  bool ok = false;
  if (f.read((uint8_t *)mg, 4) == 4 && !memcmp(mg, "RD03", 4) &&
      f.read((uint8_t *)&nCnt, 4) == 4 && f.read((uint8_t *)&eCnt, 4) == 4 &&
      f.read((uint8_t *)&gn, 2) == 2 && f.read((uint8_t *)&rs, 2) == 2 &&
      f.read((uint8_t *)&a0, 4) == 4 && f.read((uint8_t *)&a1, 4) == 4 &&
      f.read((uint8_t *)&o0, 4) == 4 && f.read((uint8_t *)&o1, 4) == 4 &&
      gn >= 1 && gn <= 1024 && a1 > a0 && o1 > o0 && nCnt > 0)
    ok = lat1 >= a0 && lat1 <= a1 && lon1 >= o0 && lon1 <= o1 &&
         lat2 >= a0 && lat2 <= a1 && lon2 >= o0 && lon2 <= o1;
  f.close();
  return ok;
}

// Find the road file for one search: the smallest downloaded pack for this
// tier, or one of the plain fallback file names.
static const char *resolveRoadPath(const char *p1, const char *p2, const char *p3, const char *tier, double lat1, double lon1, double lat2, double lon2) {
  const char *path = tier[0] ? pickRoadFileTier(tier, lat1, lon1, lat2, lon2) : nullptr;
  bool pickedRd03 = false;
  if (path) {
    File f = SD.open(path, FILE_READ);
    if (f) {
      char m[4];
      if (f.read((uint8_t *)m, 4) == 4 && !memcmp(m, "RD03", 4)) pickedRd03 = true;
      f.close();
    }
  }
  // Detailed tier: use the full RD03 file when it covers both ends. It has
  // road classes and footpaths; an RD01 pack may hold streets only.
  if (tier && !strcmp(tier, "hi") && !pickedRd03) {
    if (rd03Covers(p1, lat1, lon1, lat2, lon2)) path = p1;
    else if (p2 && rd03Covers(p2, lat1, lon1, lat2, lon2)) path = p2;
  }
  if (!path) {
    if (SD.exists(p1)) path = p1;
    else if (p2 && SD.exists(p2)) path = p2;
    else if (p3 && SD.exists(p3)) path = p3;
  }
  return path;
}

// True when the detailed-street box for a short leg is far too dense for the
// node budget. Reads only the grid index, so it costs a few small SD reads,
// not the 50-100 thousand node reads a full load would need.
static bool routeHiBoxTooDense(double lat1, double lon1, double lat2, double lon2) {
  if (!sdOk) return false;
  double d = geo::distM(lat1, lon1, lat2, lon2);
  if (d > 5000.0) return false;
  const char *path = resolveRoadPath("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", "hi", lat1, lon1, lat2, lon2);
  if (!path) return false;
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  char mg[4]; uint32_t nCnt = 0, eCnt = 0;
  bool dense = false;
  if (f.read((uint8_t *)mg, 4) == 4 && !memcmp(mg, "RD03", 4) &&
      f.read((uint8_t *)&nCnt, 4) == 4 && f.read((uint8_t *)&eCnt, 4) == 4 &&
      nCnt > 0 && nCnt <= 40000000) {
    uint16_t gn = 0, res = 0;
    float a0 = 0, a1 = 0, o0 = 0, o1 = 0;
    if (f.read((uint8_t *)&gn, 2) == 2 && f.read((uint8_t *)&res, 2) == 2 &&
        f.read((uint8_t *)&a0, 4) == 4 && f.read((uint8_t *)&a1, 4) == 4 &&
        f.read((uint8_t *)&o0, 4) == 4 && f.read((uint8_t *)&o1, 4) == 4 &&
        gn >= 1 && gn <= 1024 && a1 > a0 && o1 > o0) {
      double pad = 350.0 + d * 0.15;
      if (pad > 1500.0) pad = 1500.0;
      uint32_t est = rd03BoxCount(f, nCnt, gn, a0, a1, o0, o1, lat1, lon1, lat2, lon2, pad);
      dense = est > (uint32_t)routeNodeBudget() * (routeNodeBudget() < 800 ? 8u : DENSE_BOX_LIMIT);
    }
  }
  f.close();
  return dense;
}

static bool tryRouteFile(const char *p1, const char *p2, const char *p3, double maxDistM, double lat1, double lon1, double lat2, double lon2, std::vector<RoutePt> &sp, double &sm) {
  if (!sdOk) { routeFailReason = "No SD"; return false; }
  const char *tier = strstr(p1, "_hi.bin") ? "hi" : (strstr(p1, "_lo.bin") ? "lo" : (strstr(p1, "_xl.bin") ? "xl" : ""));
  const char *path = resolveRoadPath(p1, p2, p3, tier, lat1, lon1, lat2, lon2);
  if (!path) { routeFailReason = "No roads: use O-NAV Sync"; return false; }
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
  if (voiceBuf && !M5Cardputer.Speaker.isPlaying() &&
      !voiceContLeft && !voiceBufBusy[0] && !voiceBufBusy[1]) {
    free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0;
  }
}

static void calcRoute() {
  releaseVoiceBuf();  // give the heap to routing, not to a finished voice clip
  voicePendClear();   // a new route must not finish an old prompt
  routeFailReason = "No road route: use O-NAV Sync";
  // Turn IDs are local to a route. Clear history before planning so a new
  // route that reuses a node ID still gets its opening prompt.
  for (int h = 0; h < VOICE_HIST_N; h++) voiceHistSig[h][0] = 0;
  voiceHistNext = 0;
  voiceSayTurn = -2;
  modeReplanPending = false;
  activeRoute.clear(); activeRouteKm = 0.0; activeRouteIsStreet = false;
  routeLegEnds.clear(); navProgSeg = 0;
  destSide = 0;
  if (waypoints.empty()) return;
  // Always start from the current GPS fix when it is valid. vLat/vLon can
  // point at the destination or the map crosshair, so using them here made
  // rerouting plan from the wrong place.
  double cLat = vLat, cLon = vLon;
  if (motion.live()) {
    cLat = motion.lat(); cLon = motion.lon();
    // Walk: start from the street matched by the path shape when the match
    // is clear. Raw GPS can sit 10-15 m off and grab a parallel street; the
    // shape match keeps the route on the street the walker just used.
    double sLat, sLon;
    if (etaMode == 0 && !simOn && !locMoved && streetMatch(motion.lat(), motion.lon(), sLat, sLon)) {
      cLat = sLat; cLon = sLon;
    }
  }
  else if (!havePos(cLat, cLon) && homeValid) { cLat = homeLat; cLon = homeLon; }
  lastRouteLat = cLat; lastRouteLon = cLon;

  activeRoute.push_back({(float)cLat, (float)cLon, 0});
  bool allSt = true;
  // One route buffer for every leg and reroute; its capacity is kept.
  static std::vector<RoutePt> sp;
  for (const auto &w : waypoints) {
    sp.clear(); double sm = 0.0;
    // 1. Short leg (<= 5 km): detailed local streets (roads_hi.bin).
    // 2. Dense city short leg: detailed streets in smaller pieces. Main roads
    //    are only the last fallback for short legs: the sparse main-road
    //    graph gives long walking detours and poor turn prompts (mostly
    //    "keep left/right").
    // 3. Longer leg: main roads (roads_lo.bin) in sized chunks up to 300 km,
    //    then detailed streets at the start and end (~1.2 km). This is much
    //    cheaper than detailed-street chunks and gives a clean main-road
    //    route. Detailed streets in <= 3 km chunks are the fallback for legs
    //    up to 20 km; very long Drive legs use the coarse motorway/A-road
    //    tier (xl) first.
    double legM = geo::distM(cLat, cLon, w.lat, w.lon);
    bool okLeg = false;
    // Short leg (<= 5 km): always try the normal detailed-street search
    // first. Only when it fails (for example a box too dense for the node
    // budget) cut the leg into smaller detailed-street pieces (routeHiChunk
    // splits a failed piece in half, up to 3 times). Main roads are the last
    // fallback for short legs, never the given choice.
    if (legM <= 5000.0)
      okLeg = tryRouteFile("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", 5000.0, cLat, cLon, w.lat, w.lon, sp, sm);
    if (!okLeg && legM <= 5000.0)
      okLeg = routeChunkedHi(cLat, cLon, w.lat, w.lon, sp, sm, true);
    // Long Drive leg: the coarse motorway/A-road tier is the cheapest way
    // to cover a long distance, so try it before the main-road chunks.
    bool triedXl = false;
    if (!okLeg && etaMode == 2 && legM > 30000.0 && legM <= 1000000.0) {
      triedXl = true;
      okLeg = routeChunkedXl(cLat, cLon, w.lat, w.lon, sp, sm);
      if (okLeg) stitchHiEnds(sp, sm, cLat, cLon, w.lat, w.lon);
    }
    if (!okLeg && legM <= 300000.0) {
      okLeg = routeChunkedLo(cLat, cLon, w.lat, w.lon, sp, sm);
      if (okLeg && legM > 5000.0) stitchHiEnds(sp, sm, cLat, cLon, w.lat, w.lon);
    }
    // Fallback for legs over 5 km and up to 20 km: detailed streets in
    // <= 3 km chunks. It reads much more from the SD card, so it runs only
    // after the main roads failed (for example a rural stop far from a main
    // road). Short legs already had their detailed-street tries above.
    if (!okLeg && legM > 5000.0 && legM <= 20000.0)
      okLeg = routeChunkedHi(cLat, cLon, w.lat, w.lon, sp, sm, false);
    // Hard places (dense city, low free memory): try again with many small
    // detailed-street pieces. This takes longer but avoids a straight line.
    if (!okLeg && legM <= 20000.0) {
      routeHardMode = true;
      okLeg = routeChunkedHi(cLat, cLon, w.lat, w.lon, sp, sm, true);
      routeHardMode = false;
    }
    if (!okLeg && legM <= 300000.0) {
      routeHardMode = true;
      okLeg = routeChunkedLo(cLat, cLon, w.lat, w.lon, sp, sm);
      if (okLeg && legM > 5000.0) stitchHiEnds(sp, sm, cLat, cLon, w.lat, w.lon);
      routeHardMode = false;
    }
    // Last try for very long legs (coarse tier, Drive only, <= 1000 km).
    if (!okLeg && !triedXl && legM > 20000.0 && legM <= 1000000.0) {
      okLeg = routeChunkedXl(cLat, cLon, w.lat, w.lon, sp, sm);
      if (okLeg) stitchHiEnds(sp, sm, cLat, cLon, w.lat, w.lon);
    }
    bool addedApproach = false;
    if (okLeg) {
      if (despikeRoute(sp)) sm = routeLenM(sp);
      // Walk: finish the last metres to the waypoint as a short direct
      // approach line, so guidance ends at the destination pin and not at the
      // nearest road point. Keep it short (30 m) so the line never crosses a
      // building. Farther pins are reached by the pin-distance guidance in
      // computeNav.
      // Keep the straight line short: a long line (up to 250 m) could cut
      // across buildings and look like a route through walls. Farther off-road
      // pins are still reached by the direct pin-distance guidance in
      // computeNav, without adding a line to the route.
      if (etaMode == 0 && !sp.empty()) {
        double approachM = geo::distM(sp.back().lat, sp.back().lon, w.lat, w.lon);
        if (approachM > 2.0 && approachM <= 30.0) {
          sp.push_back({(float)w.lat, (float)w.lon, 0, 0});
          sm += approachM;
          addedApproach = true;
        }
      }
      for (const auto &p : sp) activeRoute.push_back(p);
      activeRouteKm += sm / 1000.0;
      // Continue the next leg from the final point we actually routed to:
      // normally the road snap, or the short walking approach above.
      if (!sp.empty()) { cLat = sp.back().lat; cLon = sp.back().lon; }
    } else {
      allSt = false;
      activeRouteKm += geo::distM(cLat, cLon, w.lat, w.lon) / 1000.0;
      activeRoute.push_back({(float)w.lat, (float)w.lon, 0});
      cLat = w.lat; cLon = w.lon;
    }
    // Which side of the final road is the stop on? Use the last road segment
    // (the road point before any final approach connector).
    destSide = 0;
    int se = (int)sp.size() - 1;
    if (addedApproach && se > 0) se--;
    if (okLeg && se >= 1) {
      double cosG = cos(geo::d2r(w.lat));
      double ax = (sp[se].lon - sp[se - 1].lon) * cosG, ay = sp[se].lat - sp[se - 1].lat;
      double bx = (w.lon - sp[se].lon) * cosG, by = w.lat - sp[se].lat;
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
  routeVoiceSuspended = !allSt;
  if (allSt) routeFailReason = "";
  activeRouteMode = activeRoute.size() >= 2 ? etaMode : -1;
  pinValid = true; pinLat = waypoints.back().lat; pinLon = waypoints.back().lon;
  strncpy(pinName, waypoints.back().name, 63);
  if (activeRoute.size() >= 2) voiceEtaNext = 0;  // announce the ETA for the new route
  // The plan was made from the position at the start of routing work. The
  // user may have moved since then, so do not call them off route at once.
  offRouteHoldMs = millis() + 12000;
  navBeepTurnId = -1;
  routeGen++;
}

// Sound when routing ends, so the user knows it is done even with voice off.
// Rising two-tone = route is ready. Low tone = routing failed.
// Stop any voice clip first: a skipped sound is worse than a cut prompt, and
// the first short tone can be lost when the speaker was idle for a long time.
static void routeDoneSound(bool ok) {
  if (M5Cardputer.Speaker.isPlaying()) M5Cardputer.Speaker.stop();
  M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
  delay(30);
  if (ok) {
    M5Cardputer.Speaker.tone(1500, 170);
    delay(200);
    M5Cardputer.Speaker.tone(2200, 300);
  } else {
    M5Cardputer.Speaker.tone(650, 420);
  }
}

// Re-plan the rest of the route from the current position. Keep the old
// street route if the new plan fails (never downgrade to a straight line).
static double simBearing(double aLat, double aLon, double bLat, double bLon) {
  double cosL = cos(geo::d2r((aLat + bLat) * 0.5));
  double dx = (bLon - aLon) * cosL, dy = bLat - aLat;
  return atan2(dx, dy) * 180.0 / geo::PI_D;
}

static double simTotalM() {
  double m = 0;
  for (size_t i = 1; i < activeRoute.size(); i++)
    m += geo::distM(activeRoute[i - 1].lat, activeRoute[i - 1].lon, activeRoute[i].lat, activeRoute[i].lon);
  return m;
}

static double simAlongM() {
  double m = simSegM;
  for (size_t i = 0; i < simSeg && i + 1 < activeRoute.size(); i++)
    m += geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
  return m;
}

// Put the fake position at the current segment point and let the view follow.
static void simPose() {
  if (activeRoute.size() < 2) return;
  if (simSeg >= activeRoute.size() - 1) simSeg = activeRoute.size() - 2;
  const RoutePt &a = activeRoute[simSeg], &b = activeRoute[simSeg + 1];
  double len = geo::distM(a.lat, a.lon, b.lat, b.lon);
  if (simSegM < 0.0) simSegM = 0.0;
  if (simSegM > len) simSegM = len;
  double f = len > 0.01 ? simSegM / len : 1.0;
  double lat = a.lat + (b.lat - a.lat) * f;
  double lon = a.lon + (b.lon - a.lon) * f;
  motion.simSet(lat, lon, etaSpeedKmh(), (float)simBearing(a.lat, a.lon, b.lat, b.lon));
  vLat = lat; vLon = lon;  // keep the camera on the simulated position
  dirty = true;
  barsDirty = true;
  simLastMs = millis();
}

static void simSetAlong(double m) {
  if (activeRoute.size() < 2) return;
  if (m < 0) m = 0;
  for (size_t i = 1; i < activeRoute.size(); i++) {
    const RoutePt &a = activeRoute[i - 1], &b = activeRoute[i];
    double len = geo::distM(a.lat, a.lon, b.lat, b.lon);
    if (m <= len || i + 1 == activeRoute.size()) {
      simSeg = i - 1;
      simSegM = m > len ? len : m;
      break;
    }
    m -= len;
  }
  simPose();
}

static void simStop() {
  if (simOn) { simOn = false; motion.simStop(); }
  if (locMoved) { locMoved = false; motion.simStop(); }
}

// Start or stop the simulator. On start it begins at the route start, or at
// the route point nearest the map crosshair when the map is open and panned.
static void simToggle() {
  if (simOn) {
    simStop();
    showToast("Route sim: off");
    dirty = true;
    return;
  }
  if (locMoved) {
    // Clear the "Start here" point, but still start the route sim when a
    // route is ready. Pressing I after Start here used to just return to the
    // real GPS position and never start the sim.
    locMoved = false;
    if (activeRoute.size() < 2) {
      motion.simStop();
      showToast("Real GPS location");
      dirty = true;
      return;
    }
  }
  if (activeRoute.size() < 2) { showToast("No route: plan one first"); return; }
  double startM = 0.0;
  // Start at the map crosshair only when the user really panned the map.
  // Switching from guide to map (R) leaves the view at the destination with
  // follow off; starting the sim there said "You have arrived" at once.
  bool useCross = (page == 0 && !dirMode && !follow && mapPanned);
  mapPanned = false;
  if (useCross) {
    double acc = 0.0, best = 1e18, total = 0.0;
    for (size_t i = 1; i < activeRoute.size(); i++) {
      const RoutePt &a = activeRoute[i - 1], &b = activeRoute[i];
      double len = geo::distM(a.lat, a.lon, b.lat, b.lon);
      total += len;
      double cosL = cos(geo::d2r((a.lat + b.lat) * 0.5));
      double dx = (b.lon - a.lon) * cosL, dy = b.lat - a.lat;
      double l2 = dx * dx + dy * dy;
      double t = l2 > 1e-18 ? ((vLon - a.lon) * cosL * dx + (vLat - a.lat) * dy) / l2 : 0.0;
      if (t < 0) t = 0; else if (t > 1) t = 1;
      double d = geo::distM(vLat, vLon, a.lat + (b.lat - a.lat) * t, a.lon + (b.lon - a.lon) * t);
      if (d < best) { best = d; startM = acc + len * t; }
      acc += len;
    }
    // Only use the crosshair when it is really on the route and not at the
    // destination. A pan near the end made I start almost at the destination:
    // auto-arrival then cleared the route at once, so the line vanished and
    // the map snapped back to the real GPS position.
    if (best > 30.0 || startM > total - 100.0) startM = 0.0;
  }
  simOn = true;
  simGen = routeGen;
  follow = true;
  mapPanned = false;
  simSetAlong(startM);
  // computeNav() searches near its last matched route segment. The GPS may
  // have been well along this route before I was pressed; keep simulator
  // guidance anchored to the new fake position instead of that stale index.
  navProgSeg = (int)simSeg;
  voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0;
  voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
  voiceEtaNext = 0; voiceEtaForce = false;
  offRouteHoldMs = millis() + 3000;
  navBeepTurnId = -1;
  char t[64];
  snprintf(t, sizeof(t), "SIM ON: %s  I stops  , / skip", ETA_NAMES[etaMode]);
  showToast(t);
}

// "Start here" on the map card: move the app's location to this map point.
// Every feature that uses my location (future routes, Near me, search
// distances, map follow, guidance) now starts there. Press I to return to
// the real GPS position.
static void startHereFrom(double lat, double lon) {
  float hd = motion.haveHeading() ? motion.headingDeg() : 0.0f;
  if (simOn) { simOn = false; motion.simStop(); }
  locMoved = true;
  motion.simSet(lat, lon, 0.0f, hd);  // fake pose at the map point, not moving
  vLat = lat; vLon = lon;
  follow = true; mapPanned = false;
  offRouteHoldMs = millis() + 3000;
  showToast("Start point here (I = real GPS)");
  dirty = true;
}

// Jump along the route (metres, negative = back), for testing one hard spot.
static void simSeek(double deltaM) {
  if (!simOn || activeRoute.size() < 2) return;
  double total = simTotalM();
  double target = simAlongM() + deltaM;
  if (target < 0) target = 0;
  if (target > total) target = total;
  simGen = routeGen;
  simSetAlong(target);
  navProgSeg = (int)simSeg;
  navBeepTurnId = -1;
  voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
  voiceEtaNext = 0;
  offRouteHoldMs = millis() + 2000;
  char t[48];
  snprintf(t, sizeof(t), "Sim %.2f / %.2f km", target / 1000.0, total / 1000.0);
  showToast(t);
}

// Advance the fake position along the route. Sim speed is 12x Walk/Cycle and
// 8x Drive so a 10 km walk takes about 10 minutes to test.
static void simStep(uint32_t now) {
  if (!simOn) return;
  if (activeRoute.size() < 2) { simStop(); return; }
  if (simGen != routeGen) {
    // Route changed (mode change or re-plan): stay at the same place and
    // move to the nearest point of the new route.
    double la = motion.lat(), lo = motion.lon();
    double acc = 0.0, best = 1e18, accBest = 0.0;
    for (size_t i = 1; i < activeRoute.size(); i++) {
      const RoutePt &a = activeRoute[i - 1], &b = activeRoute[i];
      double len = geo::distM(a.lat, a.lon, b.lat, b.lon);
      double cosL = cos(geo::d2r((a.lat + b.lat) * 0.5));
      double dx = (b.lon - a.lon) * cosL, dy = b.lat - a.lat;
      double l2 = dx * dx + dy * dy;
      double t = l2 > 1e-18 ? ((lo - a.lon) * cosL * dx + (la - a.lat) * dy) / l2 : 0.0;
      if (t < 0) t = 0; else if (t > 1) t = 1;
      double dd = geo::distM(la, lo, a.lat + (b.lat - a.lat) * t, a.lon + (b.lon - a.lon) * t);
      if (dd < best) { best = dd; accBest = acc + len * t; }
      acc += len;
    }
    simGen = routeGen;
    simSetAlong(accBest);
    navProgSeg = (int)simSeg;
    return;
  }
  uint32_t dtMs = now - simLastMs;
  simLastMs = now;
  if (dtMs > 300) dtMs = 300;  // no big jump after a slow screen draw
  // Real speed for the mode (same speed the ETA uses): Walk 3 mph, Cycle
  // 10 mph, Drive 20 mph (UK) or 5 / 15 / 30 km/h (metric). Prompt timing
  // and the time between prompts are then realistic for a real trip.
  float advance = etaSpeedKmh() * (1000.0f / 3600.0f) * (dtMs / 1000.0f);
  while (advance > 0.0f && simSeg + 1 < activeRoute.size()) {
    const RoutePt &a = activeRoute[simSeg], &b = activeRoute[simSeg + 1];
    double len = geo::distM(a.lat, a.lon, b.lat, b.lon);
    double left = len - simSegM;
    if (left <= 0.01) { simSeg++; simSegM = 0; continue; }
    if ((double)advance < left) { simSegM += advance; advance = 0; }
    else { advance -= (float)left; simSeg++; simSegM = 0; }
  }
  if (simSeg + 1 >= activeRoute.size()) {
    simSeg = activeRoute.size() - 2;
    simSegM = geo::distM(activeRoute[simSeg].lat, activeRoute[simSeg].lon,
                         activeRoute[simSeg + 1].lat, activeRoute[simSeg + 1].lon);
    // Walk: the route can end at the nearest path, a short way from the pin.
    // A real walker still goes to the pin, so let the sim do the same.
    if (etaMode == 0 && pinValid) {
      double la = motion.lat(), lo = motion.lon();
      double d = geo::distM(la, lo, pinLat, pinLon);
      if (d > 0.2 && advance > 0.0f) {
        float brg = simBearing(la, lo, pinLat, pinLon);
        double f = (double)advance < d ? (double)advance / d : 1.0;
        motion.simSet(la + (pinLat - la) * f, lo + (pinLon - lo) * f, etaSpeedKmh(), brg);
        vLat = motion.lat(); vLon = motion.lon();
        dirty = true; barsDirty = true; simLastMs = now;
        return;
      }
    }
    // At the destination: hold there. Auto-arrival ends guidance and the sim.
  }
  simPose();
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
  int oldProg = navProgSeg;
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
    // calcRoute() reset the progress for the failed new route; put it back
    // so the kept old route does not restart guidance from its first turn.
    navProgSeg = oldProg;
    routeDoneSound(false);
    return false;
  }
  if (oldSt) showToast("Route updated");
  voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
  routeDoneSound(activeRouteIsStreet);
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

// ---- Walking street match by path shape (turn correlation) ----
// The shape of the last walked path (gyro heading + step length, from
// MotionFusion) is compared with the road corners near the raw GPS position.
// A corner with the same turn and the same straight legs before and after it
// gives a street lock even when the GPS point is 10-15 m off and sits closer
// to a parallel street. Walk mode only. A result is used only when one corner
// is clearly better than any other, and the matched point is within 35 m of
// the raw GPS point. Otherwise the caller keeps the raw position.
struct SmNode { float lat, lon; uint32_t idx, edgeOff; uint16_t edgeCnt, mask; };
struct SmEdgeRec { uint32_t to; uint16_t distM, flags; };
struct SmHeader { uint32_t nCnt, eCnt, eBase; uint16_t gn, rs; float a0, a1, o0, o1; };
static const int SM_NODE_MAX = 160;      // road nodes cached around the walker
static const double SM_RADIUS_M = 130.0; // node cache radius from the raw point
static SmNode smNodes[SM_NODE_MAX];
static int smNodeCnt = 0;
static double smCx = 0, smCy = 0;  // point the node cache was read around
static bool smCacheOk = false;
static uint32_t smCacheMs = 0;
static uint8_t smNodeBuf[64 * 16];

static double smWrap180(double a) {
  while (a > 180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}
static double smBearing(double lat1, double lon1, double lat2, double lon2) {
  double cosL = cos(geo::d2r((lat1 + lat2) * 0.5));
  double dx = (lon2 - lon1) * cosL, dy = lat2 - lat1;
  if (dx == 0 && dy == 0) return 0;
  return atan2(dx, dy) * 180.0 / geo::PI_D;
}
static int smFindNode(uint32_t idx) {
  for (int i = 0; i < smNodeCnt; i++) if (smNodes[i].idx == idx) return i;
  return -1;
}
static bool smReadHeader(File &f, SmHeader &h) {
  char mg[4];
  if (!(f.read((uint8_t *)mg, 4) == 4 && !memcmp(mg, "RD03", 4) &&
        f.read((uint8_t *)&h.nCnt, 4) == 4 && f.read((uint8_t *)&h.eCnt, 4) == 4 &&
        f.read((uint8_t *)&h.gn, 2) == 2 && f.read((uint8_t *)&h.rs, 2) == 2 &&
        f.read((uint8_t *)&h.a0, 4) == 4 && f.read((uint8_t *)&h.a1, 4) == 4 &&
        f.read((uint8_t *)&h.o0, 4) == 4 && f.read((uint8_t *)&h.o1, 4) == 4 &&
        h.gn >= 1 && h.gn <= 1024 && h.a1 > h.a0 && h.o1 > h.o0 &&
        h.nCnt > 0 && h.nCnt <= 40000000)) return false;
  h.eBase = 32u + (uint32_t)(h.gn * h.gn + 1) * 4u + h.nCnt * 16u;
  return true;
}
static bool smLoadNodes(File &f, const SmHeader &h, double lat, double lon) {
  smNodeCnt = 0;
  smCacheOk = false;
  const uint32_t nodeBase = 32u + (uint32_t)(h.gn * h.gn + 1) * 4u;
  const double NSZ = 16.0;
  double dLat = SM_RADIUS_M / 111320.0;
  double cosL = fmax(0.05, cos(geo::d2r(lat)));
  double dLon = SM_RADIUS_M / (111320.0 * cosL);
  double la0 = fmax((double)h.a0, lat - dLat), la1 = fmin((double)h.a1, lat + dLat);
  double lo0 = fmax((double)h.o0, lon - dLon), lo1 = fmin((double)h.o1, lon + dLon);
  if (la0 > la1 || lo0 > lo1) return false;
  double laSpan = (double)h.a1 - h.a0, loSpan = (double)h.o1 - h.o0;
  int gx0 = (int)floor((lo0 - h.o0) / loSpan * h.gn), gx1 = (int)floor((lo1 - h.o0) / loSpan * h.gn);
  int gy0 = (int)floor((la0 - h.a0) / laSpan * h.gn), gy1 = (int)floor((la1 - h.a0) / laSpan * h.gn);
  if (gx0 < 0) gx0 = 0;
  if (gy0 < 0) gy0 = 0;
  if (gx1 >= h.gn) gx1 = h.gn - 1;
  if (gy1 >= h.gn) gy1 = h.gn - 1;
  static uint32_t rowBuf[513];
  for (int gy = gy0; gy <= gy1; gy++) {
    int need = gx1 - gx0 + 2;
    if (need > 513) need = 513;
    if (!f.seek(32u + (uint32_t)(gy * h.gn + gx0) * 4u)) continue;
    if (f.read((uint8_t *)rowBuf, need * 4) != need * 4) continue;
    uint32_t idx = rowBuf[0], end = rowBuf[gx1 - gx0 + 1];
    if (end > h.nCnt) end = h.nCnt;
    while (idx < end) {
      uint32_t n = end - idx;
      if (n > 64) n = 64;
      if (!f.seek(nodeBase + (uint32_t)(idx * NSZ)) || f.read(smNodeBuf, n * 16u) != (int)(n * 16u)) break;
      for (uint32_t k = 0; k < n; k++) {
        const uint8_t *p = smNodeBuf + k * 16u;
        float nlat, nlon; uint32_t off; uint16_t cnt, mask;
        memcpy(&nlat, p, 4); memcpy(&nlon, p + 4, 4); memcpy(&off, p + 8, 4);
        memcpy(&cnt, p + 12, 2); memcpy(&mask, p + 14, 2);
        if (cnt == 0) continue;
        if (mask != 0 && !(mask & 4)) continue;  // not a walk node
        if (geo::distM(lat, lon, nlat, nlon) > SM_RADIUS_M) continue;
        SmNode nn = {nlat, nlon, idx + k, off, cnt, mask};
        if (smNodeCnt < SM_NODE_MAX) {
          smNodes[smNodeCnt++] = nn;
        } else {
          int far = 0; double fd = -1.0;
          for (int q = 0; q < SM_NODE_MAX; q++) {
            double dq = geo::distM(lat, lon, smNodes[q].lat, smNodes[q].lon);
            if (dq > fd) { fd = dq; far = q; }
          }
          if (geo::distM(lat, lon, nlat, nlon) < fd) smNodes[far] = nn;
        }
      }
      idx += n;
    }
  }
  smCx = lat; smCy = lon; smCacheMs = millis();
  smCacheOk = smNodeCnt >= 2;
  return smCacheOk;
}
static bool smReadEdges(File &f, uint32_t eBase, const SmNode &nd, SmEdgeRec *out, int n) {
  if (n <= 0) return false;
  if (!f.seek(eBase + (uint32_t)nd.edgeOff * 8u)) return false;
  return f.read((uint8_t *)out, n * 8) == n * 8;
}
// Follow the road from node `from` to its neighbor `to` for `wantM` metres.
// The road must stay near its first direction (no sharp bend) and must not
// end first. Returns the end point on the road line.
static bool smFollow(File &f, uint32_t eBase, int from, int to, double wantM,
                     double &outLat, double &outLon) {
  int prev = from, cur = to;
  double dirRef = smBearing(smNodes[prev].lat, smNodes[prev].lon, smNodes[cur].lat, smNodes[cur].lon);
  double done = 0.0;
  for (int guard = 0; guard < 8; guard++) {
    double seg = geo::distM(smNodes[prev].lat, smNodes[prev].lon, smNodes[cur].lat, smNodes[cur].lon);
    if (seg <= 0.01) return false;
    if (guard > 0) {
      double b = smBearing(smNodes[prev].lat, smNodes[prev].lon, smNodes[cur].lat, smNodes[cur].lon);
      if (fabs(smWrap180(b - dirRef)) > 38.0) return false;
    }
    if (done + seg >= wantM) {
      double t = (wantM - done) / seg;
      outLat = smNodes[prev].lat + (smNodes[cur].lat - smNodes[prev].lat) * t;
      outLon = smNodes[prev].lon + (smNodes[cur].lon - smNodes[prev].lon) * t;
      return true;
    }
    done += seg;
    int en = smNodes[cur].edgeCnt > 16 ? 16 : smNodes[cur].edgeCnt;
    SmEdgeRec eb[16];
    if (!smReadEdges(f, eBase, smNodes[cur], eb, en)) return false;
    int best = -1; double bestA = 38.0;
    for (int k = 0; k < en; k++) {
      if (!edgeAllowed(eb[k].flags, 0)) continue;
      int ni = smFindNode(eb[k].to);
      if (ni < 0) continue;
      if (smNodes[ni].idx == smNodes[prev].idx) continue;
      double nb = smBearing(smNodes[cur].lat, smNodes[cur].lon, smNodes[ni].lat, smNodes[ni].lon);
      double a = fabs(smWrap180(nb - dirRef));
      if (a < bestA) { bestA = a; best = ni; }
    }
    if (best < 0) return false;
    prev = cur; cur = best;
  }
  return false;
}

static bool smCompute(double rawLat, double rawLon, double &outLat, double &outLon) {
  if (!sdOk || etaMode != 0) return false;
  if (!motion.live() || !motion.gpsFresh()) return false;
  // ---- 1. Path shape: last walked legs (straight runs) ----
  MotionFusion::Crumb cb[MotionFusion::CRUMB_N];
  int cn = motion.crumbs(cb, MotionFusion::CRUMB_N);
  if (cn < 12) return false;
  double xs[MotionFusion::CRUMB_N], ys[MotionFusion::CRUMB_N];
  int n = 0;
  double cx = 0.0, cy = 0.0;
  for (int i = 0; i < cn; i++) {
    double dx = cb[i].dx, dy = cb[i].dy;
    if (dx * dx + dy * dy < 0.0025) continue;
    cx += dx; cy += dy;
    xs[n] = cx; ys[n] = cy; n++;
  }
  if (n < 12) return false;
  // Split the path into legs. A leg ends when a step turns more than 38
  // degrees away from the direction the leg started in.
  int legS[8], legE[8];
  int legN = 0;
  int s = 0;
  while (s < n - 1 && legN < 8) {
    double refB = atan2(xs[s + 1] - xs[s], ys[s + 1] - ys[s]) * 180.0 / geo::PI_D;
    int e = s + 1;
    while (e + 1 < n) {
      double b = atan2(xs[e + 1] - xs[e], ys[e + 1] - ys[e]) * 180.0 / geo::PI_D;
      if (fabs(smWrap180(b - refB)) > 38.0) break;
      e++;
    }
    legS[legN] = s; legE[legN] = e; legN++;
    if (e >= n - 1) break;
    s = e;
  }
  // A step that crosses a corner has a mixed direction. Merge it into the
  // leg before it so it does not become a tiny leg of its own.
  for (int k = 1; k < legN;) {
    double len = hypot(xs[legE[k]] - xs[legS[k]], ys[legE[k]] - ys[legS[k]]);
    if (len < 2.5) {
      legE[k - 1] = legE[k];
      for (int q = k; q < legN - 1; q++) { legS[q] = legS[q + 1]; legE[q] = legE[q + 1]; }
      legN--;
    } else k++;
  }
  if (legN < 2) return false;
  double legLen[8], legBear[8];
  for (int k = 0; k < legN; k++) {
    legLen[k] = hypot(xs[legE[k]] - xs[legS[k]], ys[legE[k]] - ys[legS[k]]);
    legBear[k] = (legLen[k] > 0.05) ? atan2(xs[legE[k]] - xs[legS[k]], ys[legE[k]] - ys[legS[k]]) * 180.0 / geo::PI_D : 0.0;
  }
  double Llast = legLen[legN - 1], bLast = legBear[legN - 1];
  double Lprev = legLen[legN - 2], bPrev = legBear[legN - 2];
  double turnS = smWrap180(bLast - bPrev);
  if (Llast < 3.0 || Lprev < 6.0 || fabs(turnS) < 35.0) return false;
  // ---- 2. Road nodes near the raw GPS position (cached) ----
  const char *path = resolveRoadPath("/map/roads/roads_hi.bin", "/map/roads_hi.bin", "/map/roads.bin", "hi", rawLat, rawLon, rawLat, rawLon);
  if (!path) return false;
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  SmHeader h;
  if (!smReadHeader(f, h)) { f.close(); return false; }
  uint32_t nowMs = millis();
  bool needLoad = !smCacheOk || geo::distM(rawLat, rawLon, smCx, smCy) > 12.0 || (uint32_t)(nowMs - smCacheMs) > 15000u;
  if (needLoad && !smLoadNodes(f, h, rawLat, rawLon)) { f.close(); return false; }
  // ---- 3. Match the last turn with a road corner ----
  double backNeed = Lprev - fmax(8.0, 0.2 * Lprev);
  double bestScore = 1e9, secondScore = 1e9;
  double bestLat = 0, bestLon = 0;
  int bestNode = -1;
  for (int ni = 0; ni < smNodeCnt; ni++) {
    const SmNode &N = smNodes[ni];
    double dGN = geo::distM(rawLat, rawLon, N.lat, N.lon);
    if (dGN > Llast + 35.0 || dGN > 75.0) continue;
    int en = N.edgeCnt > 16 ? 16 : N.edgeCnt;
    SmEdgeRec eb[16];
    if (!smReadEdges(f, h.eBase, N, eb, en)) continue;
    double nodeBest = 1e9, mLat = 0, mLon = 0;
    for (int ia = 0; ia < en; ia++) {
      if (!edgeAllowed(eb[ia].flags, 0)) continue;
      int ai = smFindNode(eb[ia].to);
      if (ai < 0) continue;
      double din = smBearing(smNodes[ai].lat, smNodes[ai].lon, N.lat, N.lon);
      for (int ib = 0; ib < en; ib++) {
        if (ib == ia || !edgeAllowed(eb[ib].flags, 0)) continue;
        int bi = smFindNode(eb[ib].to);
        if (bi < 0 || bi == ai) continue;
        double dout = smBearing(N.lat, N.lon, smNodes[bi].lat, smNodes[bi].lon);
        double terr = fabs(smWrap180(smWrap180(dout - din) - turnS));
        if (terr > 28.0) continue;
        double hErr = fabs(smWrap180(dout - bLast));
        if (hErr > 75.0) continue;
        double fLat, fLon, bLat, bLon;
        if (!smFollow(f, h.eBase, ni, bi, Llast, fLat, fLon)) continue;
        if (!smFollow(f, h.eBase, ni, ai, backNeed, bLat, bLon)) continue;
        double dg = geo::distM(rawLat, rawLon, fLat, fLon);
        if (dg > 35.0) continue;
        double score = terr + 0.25 * hErr + 0.6 * dg;
        if (score < nodeBest) { nodeBest = score; mLat = fLat; mLon = fLon; }
      }
    }
    if (nodeBest < 1e8) {
      if (nodeBest < bestScore) {
        secondScore = bestScore; bestScore = nodeBest;
        bestLat = mLat; bestLon = mLon; bestNode = ni;
      } else if (nodeBest < secondScore) {
        secondScore = nodeBest;
      }
    }
  }
  f.close();
  // One corner must be clearly better than any other corner nearby.
  if (bestNode >= 0 && bestScore <= 50.0 && secondScore >= bestScore + 25.0) {
    outLat = bestLat; outLon = bestLon;
    return true;
  }
  return false;
}

// Street match result with a short cache: the map redraws many times a second
// and must not open the road file for each frame.
static bool streetMatch(double rawLat, double rawLon, double &outLat, double &outLon) {
  if (!sdOk || etaMode != 0 || simOn || locMoved || motion.simActive()) return false;
  static bool have = false, resOk = false;
  static double lastRawLat = 0, lastRawLon = 0, resLat = 0, resLon = 0;
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (have && (uint32_t)(now - lastMs) < 2000u &&
      geo::distM(rawLat, rawLon, lastRawLat, lastRawLon) < 4.0) {
    if (resOk) { outLat = resLat; outLon = resLon; }
    return resOk;
  }
  double mla = 0, mlo = 0;
  bool ok = smCompute(rawLat, rawLon, mla, mlo);
  have = true; lastMs = now; lastRawLat = rawLat; lastRawLon = rawLon;
  resOk = ok; resLat = mla; resLon = mlo;
  if (ok) { outLat = mla; outLon = mlo; }
  return ok;
}

// Put the displayed position on the route line when the GPS point is close
// to it, like a map app snapping the dot to the road. Sideways GPS jitter then
// no longer pulls the marker or the trail off the road centre. Guidance still
// uses the raw GPS position. Returns true when the point was snapped.
static bool snapPosToRoute(double &lat, double &lon) {
  if (simOn || locMoved || !motion.live()) return false;
  if (!activeRouteIsStreet || activeRoute.size() < 2) return false;
  int n = (int)activeRoute.size();
  int from = navProgSeg;
  if (from < 0) from = 0;
  if (from > n - 2) from = n - 2;
  int winEnd = from + 60;
  if (winEnd > n - 1) winEnd = n - 1;
  double bestD = 1e18, pLat = lat, pLon = lon, ahead = 0.0;
  for (int i = from; i < winEnd; i++) {
    double plat, plon, pd;
    closestPtOnSeg(lat, lon, activeRoute[i].lat, activeRoute[i].lon,
                   activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
    if (pd < bestD) { bestD = pd; pLat = plat; pLon = plon; }
    ahead += geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
    if (ahead > 80.0) break;
  }
  // Do not snap a user who is clearly off the route. Hysteresis: get the
  // lock at the normal limit, keep it up to a wider limit, so a 15 m city
  // GPS error does not make the dot jump off and on the line.
  static double snapHoldM = 0.0;
  static uint32_t snapGen = 0;
  if (snapGen != routeGen) { snapGen = routeGen; snapHoldM = 0.0; }
  double lim = etaMode == 0 ? 14.0 : (etaMode == 1 ? 20.0 : 28.0);
  double keepLim = lim + 8.0;
  if (bestD > (snapHoldM > 0.0 ? keepLim : lim)) { snapHoldM = 0.0; return false; }
  snapHoldM = keepLim;
  lat = pLat; lon = pLon;
  return true;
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
    double smLa, smLo;
    // Walk: when the path shape gives a clear street match, put the dot on
    // that street before the route-line snap.
    if (streetMatch(ml, mn, smLa, smLo)) { ml = smLa; mn = smLo; }
    snapPosToRoute(ml, mn);  // keep the dot on the route line, like Google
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
    view.fillRect(12, MAP_H / 2 - 20, SCR_W - 24, 38, 0x0000);
    if (sdOk) {
      const char *l1 = "No map tiles here";
      const char *l2 = "Use O-NAV Sync to download";
      view.setTextColor(C_BAD);
      view.setCursor((SCR_W - view.textWidth(l1)) / 2, MAP_H / 2 - 14);
      view.print(l1);
      view.setTextColor(H_ACCENT);
      view.setCursor((SCR_W - view.textWidth(l2)) / 2, MAP_H / 2);
      view.print(l2);
    } else {
      const char *l1 = "SD card not found";
      const char *l2 = "Reinsert the card";
      view.setTextColor(C_BAD);
      view.setCursor((SCR_W - view.textWidth(l1)) / 2, MAP_H / 2 - 14);
      view.print(l1);
      view.setTextColor(H_DIM);
      view.setCursor((SCR_W - view.textWidth(l2)) / 2, MAP_H / 2);
      view.print(l2);
    }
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

// Show the destinations already used by the user on the blank S search page.
// Keep this list independent of the place database so it remains available
// even when map search data has not been installed.
static void openRecentPlaces() {
  sQuery[0] = 0;
  sNearby = false;
  sRecentPlaces = true;
  sPending = false;
  sSearched = true;
  sSel = 0;
  sTop = 0;
  sCount = (int)recents.size();
  if (sCount > 20) sCount = 20;
  for (int i = 0; i < sCount; i++) {
    PlaceRec &p = sRes[i];
    memset(&p, 0, sizeof(p));
    p.lat = recents[i].lat;
    p.lon = recents[i].lon;
    p.zoom = 16;
    snprintf(p.en, sizeof(p.en), "%s", recents[i].name);
    snprintf(p.det, sizeof(p.det), "Recent place");
    p.distKm = -1;
  }
}

static void drawSearchView() {
  view.fillSprite(H_BG);
  // Title line: what we search for and how many results.
  view.setFont(&fonts::FreeSansBold9pt7b);
  view.setTextColor(H_TEXT);
  view.setCursor(10, 1);
  char hin[52], head[52];
  if (sRecentPlaces && !sQuery[0]) snprintf(hin, sizeof(hin), "Recent places");
  else if (sNearby && !sQuery[0]) snprintf(hin, sizeof(hin), "Near you");
  else if (sQuery[0]) snprintf(hin, sizeof(hin), "%s%s", searchRoute ? "Go: " : "Find: ", sQuery);
  else snprintf(hin, sizeof(hin), searchRoute ? "Where to?" : "Find a place");
  bool blink = !sNearby && sQuery[0] && !sPending && ((millis() / 500) & 1);
  if (blink) strcat(hin, "_");
  fitText(view, hin, SCR_W - 54, head, sizeof(head));
  view.print(head);
  view.setFont(&fonts::Font0);
  if (sSearched && (sQuery[0] || sNearby || sRecentPlaces)) {
    char c[12];
    sprintf(c, "%d", sCount);
    view.setTextColor(sCount ? H_MINT : H_WARN);
    view.setCursor(SCR_W - view.textWidth(c) - 10, 5);
    view.print(c);
  }
  view.fillRect(10, 17, SCR_W - 20, 1, H_LINE);
  if (!placesOk && !sRecentPlaces) {
    view.setTextColor(H_WARN);
    view.setCursor(8, 24); view.print("No places on the SD card");
    view.setTextColor(H_DIM);
    view.setCursor(8, 40); view.print("Use O-NAV Sync to download");
    view.setCursor(8, 54); view.print("places for your area");
    return;
  }
  if (!sQuery[0] && !sNearby && !sRecentPlaces) {
    view.setTextColor(H_TEXT);
    view.setCursor(8, 24); view.print("Type a place or airport code");
    view.setTextColor(H_DIM);
    view.setCursor(8, 38); view.print("e.g. Starbucks, Museum, JFK");
    view.setCursor(8, 52); view.print(searchRoute ? "; . move   Enter go" : "; . move   Enter map");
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
    view.setCursor(8, 26); view.print(sRecentPlaces ? "No recent places yet" : (sNearby ? (geo ? "No places nearby" : "No places.geo file") : "Nothing found"));
    view.setTextColor(H_DIM);
    view.setCursor(8, 42); view.print(sRecentPlaces ? "Places you choose will show here" : (sNearby ? (geo ? "Try a wider map view" : "Copy places.geo to SD /map/") : "Try fewer letters"));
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
    if (sNearby || sRecentPlaces) d[0] = 0;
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
    if (sRecentPlaces) snprintf(dt, sizeof(dt), "%s", "Recent place");
    else if (sNearby && hp && sp.distKm >= 0) {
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
      view.print("; . select   R: rename   Del: back");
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
  view.fillSmoothRoundRect(6, 16, SCR_W - 12, 91, 10, H_PANEL);
  static const char *keys[] = {"=  -", "; . , /", "F", "Enter", "Space", "S", "R V E U", "1 2 3", "4 5 6", "J  K", "H  I"};
  static const char *what[] = {"zoom in / out", "pan the map", "where I am", "place menu / go", "route to map centre",
                               "search places", "guide, voice, mode, units", "Explore / Near me / Go to",
                               "Saved / Settings / Info", "set home / set work",
                               "help / route sim"};
  int y = 20;
  for (int i = 0; i < 11; i++) {
    view.setTextColor(H_ACCENT);
    view.setCursor(14, y);
    view.print(keys[i]);
    view.setTextColor(H_TEXT);
    view.setCursor(66, y);
    view.print(what[i]);
    y += 8;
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
enum { CTX_NONE = 0, CTX_ENTER_PATH, CTX_TO_ROAD, CTX_FORK, CTX_CROSS, CTX_SLIGHT, CTX_MID };
struct NavResult { int kind; double turnM, remainM, totalM; int turnId; int nextKind; double nextM; int nextId; bool junction; int etaMin; bool enterPath; uint8_t ctx; bool onPath; uint8_t nextCtx; int straightJunctionId; double straightJunctionM; };
// How close to a junction before saying NOW. Keep a modest lead at high
// driving speed: the old 45 m cap could say "now" about 50 yards early.
static double turnNowM() {
  double sp = motion.live() ? (double)motion.speedKmh() / 3.6 : 0.0;
  if (sp < 0.5) return etaMode == 0 ? 15.0 : (etaMode == 1 ? 14.0 : 22.0);
  // Walk: 12-18 m gives about nine seconds of lead, so a 1 Hz GPS update
  // (with its jitter) still hears "Now, turn left" before the corner is passed.
  double lo = etaMode == 0 ? 12.0 : (etaMode == 1 ? 8.0 : 14.0);
  double hi = etaMode == 0 ? 18.0 : (etaMode == 1 ? 20.0 : 30.0);
  double m = sp * 2.2;
  if (m < lo) m = lo; else if (m > hi) m = hi;
  return m;
}

static double navBearing(double lat1, double lon1, double lat2, double lon2) {
  double cosL = cos(geo::d2r((lat1 + lat2) * 0.5));
  double dx = (lon2 - lon1) * cosL, dy = lat2 - lat1;
  if (dx == 0 && dy == 0) return 0;
  return atan2(dx, dy) * 180.0 / geo::PI_D;
}

// Shortest distance from a point to the route line just ahead of the last
// matched segment (metres). Do not scan the whole remaining route: on a loop
// or out-and-back a noisy fix near a later part of the route then looked "on
// route", so a missed turn was never replanned.
static double distToRouteM(double lat, double lon) {
  int n = (int)activeRoute.size();
  if (n < 2) return 1e18;
  int from = navProgSeg;
  if (from < 0) from = 0;
  if (from > n - 2) from = n - 2;
  int winEnd = from + 60;
  if (winEnd > n - 1) winEnd = n - 1;
  double best = 1e18, ahead = 0.0;
  for (int i = from; i < winEnd; i++) {
    double plat, plon, pd;
    closestPtOnSeg(lat, lon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
    if (pd < best) best = pd;
    ahead += geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
    // A single road segment can be longer than 80 m. Do not stop just because
    // the segment is long: stop only when the next route node is also more
    // than 80 m from the current point, so progress continues onto the next
    // segment instead of freezing at the end of a long one.
    if (ahead > 80.0 && geo::distM(lat, lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon) > 80.0) break;
  }
  return best;
}

// A turn just before a road crossing (30 m or less) is only the angle onto
// the kerb. It is often the wrong side. Drop it here so the screen text,
// the arrow and the voice all show the crossing.
static void collapseTurnBeforeCross(NavResult &res) {
  if (res.kind == NAV_NONE || res.kind == NAV_STRAIGHT || res.kind == NAV_ARRIVE) return;
  if (res.ctx == CTX_CROSS) return;
  if (res.nextKind == NAV_STRAIGHT && res.nextCtx == CTX_CROSS && res.nextM <= 30.0) {
    res.turnM += res.nextM;
    res.turnId = res.nextId;
    res.kind = NAV_STRAIGHT;
    res.ctx = CTX_CROSS;
    res.enterPath = false;
    res.junction = false;
    res.nextKind = NAV_NONE;
    res.nextM = 0.0;
    res.nextId = -1;
    res.nextCtx = CTX_NONE;
  }
}

static NavResult computeNav(double curLat, double curLon, bool haveCur) {
  NavResult res = {NAV_NONE, 0, 0, 0, -1, NAV_NONE, 0, -1, false, 1, false, CTX_NONE, false, CTX_NONE, -1, 0};
  const int n = (int)activeRoute.size();
  if (n < 2) return res;

  int bestI = 0;
  double bestD = 1e18, pLat = activeRoute[0].lat, pLon = activeRoute[0].lon;
  if (haveCur) {
    // Match the GPS point to the part of the route just ahead of the last
    // matched segment only. A look-behind window let GPS jitter pull the
    // match back across a corner (the same turn was said again and again),
    // and an unbounded scan of the rest of the route let a poor fix jump
    // ahead to a crossing street or return leg (turns came in wrong order).
    int from = navProgSeg;
    if (from < 0) from = 0;
    if (from > n - 2) from = n - 2;
    bestI = from;
    bestD = 1e18;
    double ahead = 0.0;
    int winEnd = from + 60;
    if (winEnd > n - 1) winEnd = n - 1;
    for (int i = from; i < winEnd; i++) {
      double plat, plon, pd;
      closestPtOnSeg(curLat, curLon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
      if (pd < bestD - 0.05 || (pd <= bestD + 0.05 && i < bestI)) { bestD = pd; bestI = i; pLat = plat; pLon = plon; }
      ahead += geo::distM(activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon);
      // Between two checks (0.4-0.5 s) a user moves only a few metres.
      // Do not match a crossing street or loop far ahead of a near turn.
      // Keep going while the next node is still near: a road segment can be
      // longer than 80 m, and breaking on its length froze guidance at the
      // end of that segment (the next segment was never checked).
      if (ahead > 80.0 && geo::distM(curLat, curLon, activeRoute[i + 1].lat, activeRoute[i + 1].lon) > 80.0) break;
    }
    // After a long GPS gap the point can be far along the route. Only then
    // scan the rest of the route to catch up; a normal noisy fix cannot jump
    // ahead and skip turns.
    if (bestD > 60.0) {
      double d2 = 1e18, pLat2 = pLat, pLon2 = pLon; int i2 = from;
      for (int i = from; i + 1 < n; i++) {
        double plat, plon, pd;
        closestPtOnSeg(curLat, curLon, activeRoute[i].lat, activeRoute[i].lon, activeRoute[i + 1].lat, activeRoute[i + 1].lon, plat, plon, pd);
        if (pd < d2 - 0.05 || (pd <= d2 + 0.05 && i < i2)) { d2 = pd; i2 = i; pLat2 = plat; pLon2 = plon; }
      }
      if (d2 < bestD) { bestD = d2; bestI = i2; pLat = pLat2; pLon = pLon2; }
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
  // True when the current road is a footpath (Cycle says "Continue along the footpath").
  res.onPath = (bestI + 1 < n) && activeRoute[bestI + 1].cls == 5;
  // Do not call it arrived yet when the destination is just after a turn.
  // An early return here hid the last turn (no "turn left, now" and no beep)
  // when the stop was within 12 m of the corner. Scan the last metres first;
  // the end of computeNav turns a plain straight result into NAV_ARRIVE.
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
    // A shallow "keep left/right at the fork" is only right at a split:
    // another way must leave this node in a forward direction (bit 8).
    // At a merge/join the other branch goes back, so the route is just
    // following the joined path; a small bend there is not a fork prompt.
    bool split = (activeRoute[j].xing & 8) != 0;
    bool pathFork = etaMode <= 1 && (inCls == 5 || outCls == 5) && split;
    // 15 m before the junction and 15 m after it (to ignore short bits).
    // Stop at the next junction node on each side (after using the segment to
    // it): never measure a corner by looking across a different junction. A
    // node 10 m after a left turn used to look back across that turn and come
    // out as a false "keep left" ("turn left, then keep left").
    double rem = 15.0, aLat = activeRoute[j].lat, aLon = activeRoute[j].lon;
    for (int k = j; k > 0 && rem > 0; k--) {
      double d = geo::distM(activeRoute[k - 1].lat, activeRoute[k - 1].lon, activeRoute[k].lat, activeRoute[k].lon);
      if (d >= rem) {
        double t = d > 0.001 ? rem / d : 0;
        aLat = activeRoute[k].lat + t * (activeRoute[k - 1].lat - activeRoute[k].lat);
        aLon = activeRoute[k].lon + t * (activeRoute[k - 1].lon - activeRoute[k].lon);
        rem = 0;
      } else {
        aLat = activeRoute[k - 1].lat; aLon = activeRoute[k - 1].lon; rem -= d;
        if ((activeRoute[k - 1].xing & 0x0F) && !(activeRoute[k - 1].xing & 0x10)) rem = 0;
      }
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
      } else {
        bLat = activeRoute[k + 1].lat; bLon = activeRoute[k + 1].lon; rem -= d;
        if ((activeRoute[k + 1].xing & 0x0F) && !(activeRoute[k + 1].xing & 0x10)) rem = 0;
      }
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
    if ((activeRoute[j].xing & 0x0F) == 0) {
      if (inCls == 0 || outCls == 0) return NAV_NONE;
      if (inCls == outCls) {
        // Walk: a sharp footpath corner gets a turn prompt. Gentle bends and
        // zigzags stay quiet, so the walker just follows the pavement.
        if (!(etaMode == 0 && inCls == 5 && a >= 60.0)) return NAV_NONE;
      } else if (a <= 35.0) return NAV_NONE;
    }
    // Walk or Cycle along one footpath: a bend or zigzag of the path is not a
    // junction decision, even at a node where another path joins from the
    // side or behind. Only a real split (another way continues ahead) is a
    // fork worth a prompt; otherwise the path just bends, so keep quiet.
    // Walk keeps a sharp corner of 60 degrees or more.
    if (inCls == 5 && outCls == 5 && !split && !(etaMode == 0 && a >= 60.0)) return NAV_NONE;
    // Keep/bear hints only for shallow forks (under 45 deg, 50 on a path).
    // A normal corner is a turn, and a tight one (120 deg or more) is sharp.
    // A path fork of only a few degrees (the path just carries on) is quiet.
    // A real road fork (3 or more streets) speaks even at 8 deg: a narrow
    // split on a one-way system still needs "Keep left/right at the fork".
    // A gentle bend of one road is not a turn: no prompt at all.
    bool realFork = (activeRoute[j].xing & 3) >= 2 || split;
    double minTurn = pathFork ? 8.0 : (realFork ? 8.0 : (etaMode == 0 ? 25.0 : 28.0));
    double slightMax = pathFork ? 50.0 : 45.0;
    if (a < minTurn) return NAV_NONE;
    if (a < slightMax) {
      if (!split) return NAV_NONE;  // merge/join or a bend: not a fork
      return delta > 0 ? NAV_SLIGHT_R : NAV_SLIGHT_L;
    }
    if (a < 120.0) return delta > 0 ? NAV_RIGHT : NAV_LEFT;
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
  // A keep/bear hint (not a real turn).
  auto isKeepKind = [](int k) -> bool {
    return k == NAV_SLIGHT_L || k == NAV_SLIGHT_R;
  };
  auto leadBend = [&](int j, int jKind, int &kOut, int &kindOut, double &toJ) -> bool {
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
      // Only a real bend before the turn, not a gentle curve of the road.
      if (a < 45.0) continue;
      int kd;
      if (a < 120.0) kd = delta > 0 ? NAV_RIGHT : NAV_LEFT;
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
    // An island node (bit 16) is a shape point on the route, not a choice:
    // skip it unless the road class changes here. Its angle is measured with
    // the next real junction, across the island.
    if (xj & 0x10) {
      uint8_t iCls = activeRoute[j].cls;
      uint8_t oCls = (j + 1 < n) ? activeRoute[j + 1].cls : 0;
      if (!(iCls && oCls && iCls != oCls)) continue;
    }
    // The tail of a junction cluster already behind us (two junction nodes a
    // few metres apart at one corner) must not give a second turn.
    if (xj & 0x0F) {
      int q0 = j;
      while (q0 > 0 && (activeRoute[q0 - 1].xing & 0x0F) && !(activeRoute[q0 - 1].xing & 0x10) &&
             geo::distM(activeRoute[q0 - 1].lat, activeRoute[q0 - 1].lon, activeRoute[q0].lat, activeRoute[q0].lon) <= 30.0)
        q0--;
      int eEnd = j;
      while (eEnd + 1 < n - 1 && (activeRoute[eEnd + 1].xing & 0x0F) && !(activeRoute[eEnd + 1].xing & 0x10) &&
             geo::distM(activeRoute[eEnd].lat, activeRoute[eEnd].lon, activeRoute[eEnd + 1].lat, activeRoute[eEnd + 1].lon) <= 30.0)
        eEnd++;
      double d0 = 0.0;
      for (int q = q0; q < j; q++)
        d0 += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
      if (s - d0 <= sCur + 1.0) {
        // The first node of this cluster is behind us. Skip the rest of the
        // cluster tail only when q0 was a real turn of the same direction. If
        // q0 was only a bend (no turn), the next node is the first real turn
        // and must stay: otherwise the last turn disappears just before it.
        // Two opposite turns on a short link also keep the tail.
        int k0 = turnAt(q0, q0);
        if (k0 != NAV_NONE) {
          // Keep the tail for a second, opposite move only when at least one
          // of the two moves is a real turn (a short link between two real
          // turns). Two opposite keep hints (left then right) at one junction
          // cluster are not two moves: the corner was measured at two nodes
          // of the same junction. Skip the tail so it gives no second, 
          // opposite prompt.
          bool oppositeReal = false;
          for (int r = j; r <= eEnd; r++) {
            int kr = turnAt(r, r);
            if (kr != NAV_NONE && turnDir(kr) != turnDir(k0) &&
                (!isKeepKind(k0) || !isKeepKind(kr))) { oppositeReal = true; break; }
          }
          if (!oppositeReal) {
            // Keep s in step with the route when the tail of this cluster is
            // skipped, so later turn distances are still measured from here.
            for (int q = j; q < eEnd; q++)
              s += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
            j = eEnd;
            continue;
          }
        }
      }
    }
    uint8_t inClsJ = activeRoute[j].cls;
    uint8_t outClsJ = (j + 1 < n) ? activeRoute[j + 1].cls : 0;
    // A class of 0 is "unknown" (route ends, start point, final approach
    // connector): it is not a road-type change and gives no turn prompt.
    bool classChgJ = inClsJ && outClsJ && inClsJ != outClsJ;
    // Only real junctions (degree >= 3) or a road-type change can be a turn.
    if (!(xj & 0x0F) && !classChgJ) continue;
    int j2 = j;
    if (xj & 0x0F) {
      while (j2 + 1 < n - 1 && (activeRoute[j2 + 1].xing & 0x0F) && !(activeRoute[j2 + 1].xing & 0x10) &&
             geo::distM(activeRoute[j2].lat, activeRoute[j2].lon, activeRoute[j2 + 1].lat, activeRoute[j2 + 1].lon) <= 30.0)
        j2++;
    }
    int jEnd = j2;
    uint8_t inCls = activeRoute[j].cls;
    uint8_t outCls = (j2 + 1 < n) ? activeRoute[j2 + 1].cls : 0;
    // Split junction clusters that hold two turns.
    // Two or more junction nodes close together are normally one corner and
    // one turn. But a short link between two real turns (for example turn left
    // onto a 15 m road, then right onto the footpath) must give both moves.
    // If the first turn is dropped, "turn right" points at the first junction
    // and the user turns too early.
    double link = 0.0;
    if (j2 > j) {
      for (int q = j; q < j2; q++)
        link += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
    }
    int jStart = j;
    double sStart = s;
    int kStart = (j2 > j && link >= 8.0) ? turnAt(jStart, jStart) : NAV_NONE;
    int kEnd = NAV_NONE;
    int k;
    // A junction cluster that ends with a road-type change (street to footpath
    // or back) is a turn onto the new road: measure the turn at the node that
    // actually changes class. If the edge out of j already has the new class,
    // the corner is at j, not at the tail j2 (10 m further on). Measuring at
    // j2 made a real left turn look like a shallow "keep left" from far away,
    // then change back to "turn left" only a few metres before the corner.
    if (j2 > j && inCls != outCls) {
      int toJ = j2;
      for (int q = j; q < j2; q++) {
        if (activeRoute[q].cls != activeRoute[q + 1].cls) { toJ = q; break; }
      }
      while (j < toJ) {
        s += geo::distM(activeRoute[j].lat, activeRoute[j].lon, activeRoute[j + 1].lat, activeRoute[j + 1].lon);
        j++;
      }
      j2 = j;
      xj = activeRoute[j].xing;
      inCls = activeRoute[j].cls;
      outCls = (j2 + 1 < n) ? activeRoute[j2 + 1].cls : 0;
      k = turnAt(j, j2);
      kEnd = (kStart != NAV_NONE) ? turnAt(j2, j2) : NAV_NONE;
    } else {
      k = turnAt(j, j2);
      kEnd = (kStart != NAV_NONE) ? turnAt(j2, j2) : NAV_NONE;
    }
    // A merged corner measurement can hide a real turn inside the cluster.
    // This can also make a sharp turn look like a shallow fork when nearby
    // pavement/road nodes bend the combined bearing. Prefer a measured real
    // turn over a merged keep hint.
    int forcedTurnNode = -1;
    if ((k == NAV_NONE || isKeepKind(k)) && j2 > j) {
      bool preferReal = isKeepKind(k);
      for (int r = j; r <= j2; r++) {
        int kr = turnAt(r, r);
        if (kr != NAV_NONE && (!preferReal || !isKeepKind(kr))) {
          k = kr; forcedTurnNode = r; break;
        }
      }
      if (k == NAV_NONE || (preferReal && isKeepKind(k))) {
        // A turn at the start of a short cluster cannot be measured alone
        // (the next junction node is only a few metres away). Measure from
        // that node to the end of the cluster instead.
        for (int r = j + 1; r <= j2; r++) {
          int kr = turnAt(r, j2);
          if (kr != NAV_NONE && (!preferReal || !isKeepKind(kr))) {
            k = kr; forcedTurnNode = r; break;
          }
        }
      }
    }
    // A class-change corner can itself be straight (the road class changes
    // while the road runs on). Do not skip the rest of the merged junction
    // cluster: a real turn at a later node in that cluster must still speak.
    if ((k == NAV_NONE || isKeepKind(k)) && jEnd > j) {
      bool preferReal = isKeepKind(k);
      for (int r = j + 1; r <= jEnd; r++) {
        int kr = turnAt(r, r);
        if (kr != NAV_NONE && (!preferReal || !isKeepKind(kr))) {
          k = kr; forcedTurnNode = r; break;
        }
      }
      if (k == NAV_NONE || (preferReal && isKeepKind(k))) {
        for (int r = j + 1; r <= jEnd; r++) {
          int kr = turnAt(r, jEnd);
          if (kr != NAV_NONE && (!preferReal || !isKeepKind(kr))) {
            k = kr; forcedTurnNode = r; break;
          }
        }
      }
      if (k != NAV_NONE) {
        j2 = jEnd;
        xj = activeRoute[forcedTurnNode].xing ? activeRoute[forcedTurnNode].xing : xj;
        inCls = activeRoute[forcedTurnNode].cls;
        outCls = (forcedTurnNode + 1 < n) ? activeRoute[forcedTurnNode + 1].cls : 0;
      }
    }
    // Two opposite keep hints at one short cluster are one corner, not two
    // moves. Only split into two prompts when at least one move is a real
    // turn (or both keep hints point the same way).
    if (kStart != NAV_NONE && kEnd != NAV_NONE && turnDir(kStart) != turnDir(kEnd) &&
        !(isKeepKind(kStart) && isKeepKind(kEnd))) {
      uint8_t ninCls = activeRoute[j2].cls;
      uint8_t noutCls = (j2 + 1 < n) ? activeRoute[j2 + 1].cls : 0;
      uint8_t nctx = CTX_NONE;
      if (ninCls >= 2 && ninCls != 5 && noutCls == 5) nctx = CTX_ENTER_PATH;
      else if (ninCls == 5 && noutCls > 0 && noutCls != 5) nctx = CTX_TO_ROAD;
      else if ((kEnd == NAV_SLIGHT_L || kEnd == NAV_SLIGHT_R) && activeRoute[j2].xing) {
        bool pf = etaMode <= 1 && (ninCls == 5 || noutCls == 5);
        nctx = (((activeRoute[j2].xing & 11) < 2) && !pf) ? CTX_SLIGHT : CTX_FORK;
      }
      if (res.kind == NAV_NONE) {
        res.kind = kStart; res.turnM = sStart - sCur; res.turnId = jStart;
        res.junction = false; res.ctx = CTX_NONE; res.enterPath = false;
        res.nextKind = kEnd; res.nextM = link; res.nextId = j2; res.nextCtx = nctx;
        return res;
      } else {
        res.nextKind = kStart; res.nextM = sStart - sFirst; res.nextId = jStart; res.nextCtx = CTX_NONE;
        return res;
      }
    }
    // A same-class cluster may start on a gentle bend and turn at a later
    // node (for example a path fork 5 m after a bend). Report the turn at the
    // node that really turns, so it does not move to the next node after we
    // pass the first one and give the same turn twice.
    int turnNode = j;
    double turnS = s;
    if (forcedTurnNode >= 0) {
      turnNode = forcedTurnNode;
      for (int q = j; q < forcedTurnNode; q++)
        turnS += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
    } else if (k != NAV_NONE && j2 > j && inCls == outCls && turnAt(j, j) == NAV_NONE) {
      for (int r = j + 1; r <= j2; r++) {
        int kr = turnAt(r, r);
        if (kr != NAV_NONE && turnDir(kr) == turnDir(k)) {
          turnNode = r;
          turnS = s;
          for (int q = j; q < r; q++)
            turnS += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
          break;
        }
      }
    }
    // The action word must not change as the user gets closer to the same
    // turn. A merged cluster angle can differ from the angle at the node that
    // really turns (for example "Slight right" far away, "Turn right" at
    // the corner). When the reported turn is one node inside the cluster, use
    // the angle measured at that node every time.
    if (k != NAV_NONE) {
      int kn = turnAt(turnNode, turnNode);
      if (kn != NAV_NONE) k = kn;
    }
    // A path fork with another footpath on the left and on the right of the
    // way the route carries on: the route takes the middle footpath. Say so
    // instead of "turn left" / "keep left at the fork".
    auto midPair = [&](int a, int b) -> int {
      for (int q = a; q <= b; q++) if ((activeRoute[q].xing & 0x60) == 0x60) return q;
      for (int i = a; i <= b; i++) {
        uint8_t xi = activeRoute[i].xing & 0x60;
        if (!xi) continue;
        double dd = 0.0;
        for (int k2 = i + 1; k2 <= b; k2++) {
          dd += geo::distM(activeRoute[k2 - 1].lat, activeRoute[k2 - 1].lon,
                           activeRoute[k2].lat, activeRoute[k2].lon);
          if (dd > 10.0) break;
          uint8_t xk = activeRoute[k2].xing & 0x60;
          if (!xk) continue;
          if (((xi & 0x20) && (xk & 0x40)) || ((xi & 0x40) && (xk & 0x20))) return i;
        }
      }
      return -1;
    };
    bool midFork = false;
    int midP = -1;
    if (etaMode <= 1 && inCls >= 1 && outCls >= 4 && j > 0 && j2 + 1 < n) {
      midP = midPair(j, j2);
      if (midP >= 0) {
        double fb1 = navBearing(activeRoute[j - 1].lat, activeRoute[j - 1].lon, activeRoute[j].lat, activeRoute[j].lon);
        double fb2 = navBearing(activeRoute[j2].lat, activeRoute[j2].lon, activeRoute[j2 + 1].lat, activeRoute[j2 + 1].lon);
        double fdd = fb2 - fb1;
        while (fdd > 180) fdd -= 360;
        while (fdd < -180) fdd += 360;
        if (fabs(fdd) <= 60.0) midFork = true;
      }
    }
    // Walk or Cycle straight across a road at a crossing node. The route
    // arrives on a path/pedestrian street and leaves on one (class 4/5), so
    // any angle across the road is still a crossing. A left/right angle at the
    // crossing is chained after it ("Cross the road, then turn right").
    int crossNode = -1;
    for (int q = j; q <= j2; q++) if (activeRoute[q].xing & 4) { crossNode = q; break; }
    bool crossHere = (etaMode <= 1 && crossNode >= 0 &&
                      activeRoute[crossNode].cls > 0 &&
                      (crossNode + 1 < n ? activeRoute[crossNode + 1].cls : 0) > 0 &&
                      ((activeRoute[crossNode].cls >= 4 &&
                        (crossNode + 1 < n ? activeRoute[crossNode + 1].cls : 0) >= 4) ||
                       (activeRoute[crossNode].cls == 3 &&
                        (crossNode + 1 < n ? activeRoute[crossNode + 1].cls : 0) == 3)));
    // Remember real intersections where the route carries on with the same
    // road and no manoeuvre is needed. Voice guidance can reassure the user
    // close to the junction without treating ordinary bends as decisions.
    if (k == NAV_NONE && !crossHere && !midFork && (xj & 3) >= 2 && inCls == outCls && j > 0 && j2 + 1 < n) {
      double before = navBearing(activeRoute[j - 1].lat, activeRoute[j - 1].lon,
                                 activeRoute[j].lat, activeRoute[j].lon);
      double after = navBearing(activeRoute[j2].lat, activeRoute[j2].lon,
                                activeRoute[j2 + 1].lat, activeRoute[j2 + 1].lon);
      double delta = after - before;
      while (delta > 180) delta -= 360;
      while (delta < -180) delta += 360;
      if (fabs(delta) <= 30.0 && res.straightJunctionId < 0) {
        res.straightJunctionId = j;
        res.straightJunctionM = s - sCur;
      }
    }
    // Walk and Cycle straight from a street into a path, or from a path onto
    // a street. This catches an entrance that is straight ahead (no bearing
    // change), so an obscure park or estate cut-through still gets a cue.
    uint8_t straightCtx = CTX_NONE;
    if (midFork) {
      k = NAV_NONE;
      turnNode = midP;
      turnS = s;
      for (int q = j; q < midP; q++)
        turnS += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
      straightCtx = CTX_MID;
    } else if (etaMode <= 1 && k == NAV_NONE && !crossHere) {
      if (inCls >= 2 && inCls != 5 && outCls == 5) straightCtx = CTX_ENTER_PATH;
      else if (inCls == 5 && outCls > 0 && outCls != 5) straightCtx = CTX_TO_ROAD;
    }
    bool ctxManoeuvre = crossHere || straightCtx != CTX_NONE;
    int crossNext = NAV_NONE;
    int preTurnNode = -1;
    double preTurnS = 0.0, crossS = s;
    if (crossHere && crossNode >= 0) {
      crossS = s;
      for (int q = j; q < crossNode; q++)
        crossS += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
      // A real turn at an earlier node of the same junction cluster comes
      // before the crossing: say "Turn left, then cross the road".
      if (turnNode < crossNode && k != NAV_NONE && !isKeepKind(k)) {
        preTurnNode = turnNode; preTurnS = turnS;
      }
      // A turn just before a crossing (30 m or less) is only the angle onto
      // the kerb. It is often the wrong side. Drop it here so screen text,
      // arrow and voice all show the crossing.
      bool dropPreTurn = (preTurnNode >= 0 && crossS - preTurnS <= 30.0);
      if (dropPreTurn) preTurnNode = -1;
      int kc = turnAt(crossNode, crossNode);
      if (preTurnNode < 0) k = dropPreTurn ? kc : (kc != NAV_NONE ? kc : k);
      if (preTurnNode < 0) {
        turnNode = crossNode;
        turnS = crossS;
        if (k != NAV_NONE && !isKeepKind(k)) crossNext = k;
      }
    }
    if (k != NAV_NONE || ctxManoeuvre) {
      uint8_t ctx = CTX_NONE;
      if (crossHere && preTurnNode < 0) ctx = CTX_CROSS;
      else if (straightCtx != CTX_NONE) ctx = straightCtx;
      else if (inCls >= 2 && inCls != 5 && outCls == 5) ctx = CTX_ENTER_PATH;
      else if (inCls == 5 && outCls > 0 && outCls != 5) ctx = CTX_TO_ROAD;
      // A shallow split at a junction is a fork on roads too, not only on
      // footpaths: Walk says "Keep left/right at the fork" there as well.
      // A gentle bend of one road (no extra street at the node, not a path
      // fork) is a real slight turn: say "Slight left/right" there.
      else if ((k == NAV_SLIGHT_L || k == NAV_SLIGHT_R) && xj) {
        bool pf = etaMode <= 1 && (inCls == 5 || outCls == 5);
        // Use the xing bits of the node that really turns, so a fork hint
        // does not switch between "Slight" and "Keep ... at the fork" on
        // the way to the same turn.
        uint8_t xf = activeRoute[turnNode].xing ? activeRoute[turnNode].xing : xj;
        ctx = (((xf & 11) < 2) && !pf) ? CTX_SLIGHT : CTX_FORK;
      }
      int kk = ((crossHere && preTurnNode < 0) || straightCtx != CTX_NONE) ? NAV_STRAIGHT : k;
      if (res.kind == NAV_NONE) {
        int bk = -1, bkind = NAV_NONE; double bToJ = 0.0;
        if (!crossHere && xj && leadBend(turnNode, k, bk, bkind, bToJ) &&
            (turnS - sCur) - bToJ > 1.0) {  // never announce a bend already passed
          res.kind = bkind; res.turnM = (turnS - sCur) - bToJ; res.turnId = bk; sFirst = turnS;
          res.junction = false; res.ctx = CTX_NONE; res.enterPath = false;
          res.nextKind = k; res.nextM = bToJ; res.nextId = turnNode;
          return res;
        }
        int useTurnNode = (preTurnNode >= 0) ? preTurnNode : turnNode;
        double useTurnS = (preTurnNode >= 0) ? preTurnS : turnS;
        res.kind = kk; res.turnM = useTurnS - sCur; res.turnId = useTurnNode; sFirst = useTurnS;
        res.junction = false; res.ctx = ctx;
        res.enterPath = (ctx == CTX_ENTER_PATH);
        if (preTurnNode >= 0) {
          // Turn first, then cross the road a few metres later.
          res.nextKind = NAV_STRAIGHT; res.nextM = crossS - preTurnS; res.nextId = crossNode; res.nextCtx = CTX_CROSS;
        } else if (crossNext != NAV_NONE) {
          res.nextKind = crossNext; res.nextM = 1.0; res.nextId = turnNode; res.nextCtx = CTX_NONE;
        }
        for (int q = j; q <= j2; q++) if ((activeRoute[q].xing & 3) >= 2) { res.junction = true; break; }
      } else {
        int useTurnNode = (preTurnNode >= 0) ? preTurnNode : turnNode;
        double useTurnS = (preTurnNode >= 0) ? preTurnS : turnS;
        res.nextKind = kk; res.nextM = useTurnS - sFirst; res.nextId = useTurnNode; res.nextCtx = ctx;
        collapseTurnBeforeCross(res);
        return res;
      }
    }
    // Account for every node in the cluster we are about to jump over. The
    // old code only added the next link, so every cluster left the route
    // distance s too short and turns were announced at the wrong distance.
    for (int q = j; q < jEnd; q++)
      s += geo::distM(activeRoute[q].lat, activeRoute[q].lon, activeRoute[q + 1].lat, activeRoute[q + 1].lon);
    j = jEnd;
  }
  if (res.kind != NAV_NONE) {
    collapseTurnBeforeCross(res);
    return res;
  }
  // Walk: "Arrived" means the destination itself, not the end of the snapped
  // road line. When an off-road stop (a square, park, or a path with no link
  // to the road graph) leaves a gap, keep guiding by the direct distance to
  // the destination pin instead of claiming arrival there. Cycle and Drive
  // end on the nearest road to the stop: a car cannot reach a square or park
  // pin, so there the road end is the arrival point.
  if (res.remainM < 6.0 && etaMode == 0 && pinValid && haveCur) {
    double pinD = geo::distM(curLat, curLon, pinLat, pinLon);
    if (pinD > 20.0) {
      res.kind = NAV_STRAIGHT;
      res.remainM = pinD;
      res.turnM = pinD;
      return res;
    }
  }
  res.kind = res.remainM < 6.0 ? NAV_ARRIVE : NAV_STRAIGHT;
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
// Name of the move after the next one, with its crossing/fork context.
static const char *navNextName(const NavResult &nav) {
  if (nav.nextKind == NAV_STRAIGHT && nav.nextCtx == CTX_CROSS) return "Cross";
  if (nav.nextKind == NAV_STRAIGHT && nav.nextCtx == CTX_MID) return "Mid path";
  return navShortName(nav.nextKind);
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
static const int VOICE_PACK_MAX = 256;  // voice.pak has 220 clips today; room for more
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
// Pick where a chunk ends when more audio follows. It looks for a short
// quiet run (a gap between words) in the last 60 ms of the chunk and splits
// in the middle of it, so the pause between chunks sounds natural. When no
// quiet point is near, the chunk ends at its full length.
static size_t voiceQuietSplit(const uint8_t *b, size_t n) {
  const size_t Q = 96, SPAN = 720;  // 8 ms quiet run (at 12 kHz), last 60 ms
  if (n <= Q + SPAN) return n;
  for (size_t off = 0; off <= SPAN; off++) {
    size_t end = n - off;
    bool ok = true;
    for (size_t i = end - Q; i < end; i++) {
      int v = (int)b[i] - 128;
      if (v < -4 || v > 4) { ok = false; break; }
    }
    if (ok) return end - Q / 2;
  }
  return n;
}

// Called by the speaker task when it has finished reading a chunk buffer.
// The main loop can then fill that half again with the next chunk.
static void voiceBufRelease(void *args, const void *data, uint8_t channel) {
  (void)args; (void)channel;
  if (!voiceBuf) return;
  if ((const uint8_t *)data == voiceBuf) voiceBufBusy[0] = false;
  else if ((const uint8_t *)data == voiceBuf + VOICE_HALF) voiceBufBusy[1] = false;
}

static bool voiceEnsureBuf() {
  if (!voiceInited) {
    voiceInited = true;
    M5Cardputer.Speaker.setBufferReleaseCallback(nullptr, voiceBufRelease);
  }
  if (voiceBuf && voiceBufCap >= VOICE_CHUNK) return true;
  if (voiceBuf) { free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0; }
  voiceBuf = (uint8_t *)malloc(VOICE_CHUNK);
  if (!voiceBuf) {
    snprintf(voiceErr, sizeof(voiceErr), "Low RAM voice (heap %luK)", (unsigned long)(ESP.getFreeHeap() / 1024));
    return false;
  }
  voiceBufCap = VOICE_CHUNK;
  voiceBufBusy[0] = voiceBufBusy[1] = false;
  return true;
}

// Read one chunk (VOICE_HALF at most) into buf. When more audio follows the
// chunk is cut at a short quiet run, so the join at the speaker is in a pause
// between words. Returns the bytes to play (0 on error).
static int voiceReadChunk(const char *name, bool inPack, const char *loosePath,
                          uint32_t fileOff, uint32_t left, uint8_t *buf) {
  size_t want = left < VOICE_HALF ? (size_t)left : VOICE_HALF;
  int rd = 0;
  if (inPack) {
    const VoicePackEnt *pe2 = voicePackFind(name);
    if (!pe2) { snprintf(voiceErr, sizeof(voiceErr), "No clip %s", name); return 0; }
    File pf = SD.open(voicePackFile, FILE_READ);
    if (pf && pf.seek(fileOff)) rd = pf.read(buf, want);
    if (pf) pf.close();
  } else {
    File lf = SD.open(loosePath, FILE_READ);
    if (lf && lf.seek(fileOff)) rd = lf.read(buf, want);
    if (lf) lf.close();
  }
  if (rd <= 0) {
    snprintf(voiceErr, sizeof(voiceErr), "Read fail %s.pcm", name);
    return 0;
  }
  if ((uint32_t)rd < left) {
    size_t play = voiceQuietSplit(buf, (size_t)rd);
    if (play > 0) rd = (int)play;
  }
  return rd;
}

// Read the next chunk into one free half buffer and queue it on the voice
// channel. first=true clears anything old on the channel (start of a clip);
// later chunks queue behind the previous one, so they play with no gap.
static bool voiceQueueChunk(int half, const char *name, bool inPack, const char *loosePath,
                            uint32_t rate, uint32_t &fileOff, uint32_t &left, bool first) {
  if (!voiceEnsureBuf()) return false;
  uint8_t *buf = voiceBuf + (size_t)half * VOICE_HALF;
  int rd = voiceReadChunk(name, inPack, loosePath, fileOff, left, buf);
  if (rd <= 0) return false;
  M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
  voiceBufBusy[half] = true;
  if (!M5Cardputer.Speaker.playRaw(buf, (size_t)rd, rate, false, 1, VOICE_CH, first)) {
    voiceBufBusy[half] = false;
    snprintf(voiceErr, sizeof(voiceErr), "Speaker failed (heap %luK)", (unsigned long)(ESP.getFreeHeap() / 1024));
    return false;
  }
  fileOff += (uint32_t)rd;
  left -= (uint32_t)rd;
  return true;
}

// First chunk of a clip: store where the rest lives, then fill the speaker
// queue (up to two chunks are queued ahead). Later chunks are fed by
// voiceContTick. The caller waits until the speaker is idle first.
static bool voicePlayChunk(const char *name, bool inPack, const char *loosePath, uint32_t rate,
                           uint32_t fileOff, uint32_t left) {
  if (left == 0) return false;
  // A release callback for a stopped clip can still arrive late. Clear the
  // flags now so leftover "busy" state does not block the new clip.
  voiceBufBusy[0] = false; voiceBufBusy[1] = false;
  voiceContRate = rate;
  voiceContInPack = inPack;
  snprintf(voiceContName, sizeof(voiceContName), "%s", name);
  snprintf(voiceContPath, sizeof(voiceContPath), "%s", inPack ? "" : loosePath);
  voiceContFileOff = fileOff;
  voiceContLeft = left;
  if (!voiceQueueChunk(0, voiceContName, voiceContInPack, voiceContPath, voiceContRate,
                       voiceContFileOff, voiceContLeft, true)) {
    voiceContLeft = 0;
    return false;
  }
  if (voiceContLeft > 0 && !voiceBufBusy[1]) {
    if (!voiceQueueChunk(1, voiceContName, voiceContInPack, voiceContPath, voiceContRate,
                         voiceContFileOff, voiceContLeft, false)) {
      voiceContLeft = 0;  // keep the first chunk playing, drop the rest
      if (voiceErr[0]) showToast(voiceErr);
    }
  }
  return true;
}

// Keep the speaker queue full while a long clip is under way. Returns true
// while more bytes still need to be queued.
static bool voiceContTick(uint32_t now) {
  if (!voiceContLeft) return false;
  if (!voiceOn) { voiceContLeft = 0; return false; }
  char cn[24], cp[72];
  snprintf(cn, sizeof(cn), "%s", voiceContName);
  snprintf(cp, sizeof(cp), "%s", voiceContPath);
  for (int half = 0; half < 2 && voiceContLeft > 0; half++) {
    if (voiceBufBusy[half]) continue;
    if (!voiceQueueChunk(half, cn, voiceContInPack, cp, voiceContRate,
                         voiceContFileOff, voiceContLeft, false)) {
      voiceContLeft = 0;
      if (voiceErr[0]) showToast(voiceErr);
      return false;
    }
    voiceLastMs = now;
  }
  return voiceContLeft > 0;
}

// Play one clip now: find it, read its rate, and start its first chunk. The
// buffer is one chunk (12 kB at most), kept between prompts and freed before
// routing. Clips longer than one chunk continue through voiceCont.
static bool voicePlayOne(const char *name) {
  voiceErr[0] = 0;
  if (!voiceOn || !sdOk || !name) return false;
  if (M5Cardputer.Speaker.isPlaying()) return false;
  const VoicePackEnt *pe = voicePackFind(name);
  char loosePath[72] = "";
  uint32_t fileBase = 0;  // file offset of the clip header
  size_t sz = 0;
  if (pe) {
    sz = pe->len;
    fileBase = pe->off;
    File pf = SD.open(voicePackFile, FILE_READ);
    if (!pf || !pf.seek(pe->off)) {
      if (pf) pf.close();
      snprintf(voiceErr, sizeof(voiceErr), "Open fail %s.pcm", name);
      return false;
    }
    pf.close();
  } else {
    const char *p = voiceFind(name);
    char direct[72];
    if (!p) {
      snprintf(direct, sizeof(direct), "/map/voice/%s.pcm", name);
      if (SD.exists(direct)) p = direct;
      else {
        snprintf(direct, sizeof(direct), "/map/voice/O-NAV-voice/%s.pcm", name);
        if (SD.exists(direct)) p = direct;
      }
    }
    if (!p) {
      if (!voiceHaveClips()) snprintf(voiceErr, sizeof(voiceErr), "No voice.pak in /map");
      else snprintf(voiceErr, sizeof(voiceErr), "No clip %s (%d found)", name, voiceClipCount());
      return false;
    }
    snprintf(loosePath, sizeof(loosePath), "%s", p);
    File f = SD.open(loosePath, FILE_READ);
    if (!f) { snprintf(voiceErr, sizeof(voiceErr), "Open fail %s.pcm", name); return false; }
    sz = f.size();
    f.close();
  }
  uint32_t rate = 8000;
  size_t off = 0;
  uint8_t hdr[6];
  int hr = 0;
  if (pe) {
    File rf = SD.open(voicePackFile, FILE_READ);
    if (rf && rf.seek(fileBase)) hr = rf.read(hdr, 6);
    if (rf) rf.close();
  } else {
    File rf = SD.open(loosePath, FILE_READ);
    if (rf) hr = rf.read(hdr, 6);
    if (rf) rf.close();
  }
  if (hr == 6 && memcmp(hdr, "CMV1", 4) == 0) {
    rate = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8);
    if (rate < 4000 || rate > 32000) {
      snprintf(voiceErr, sizeof(voiceErr), "Bad size %s.pcm", name);
      return false;
    }
    off = 6;
  }
  size_t data = sz > off ? sz - off : 0;
  if (data < 8 || data > VOICE_CLIP_MAX) {
    snprintf(voiceErr, sizeof(voiceErr), "Bad size %s.pcm", name);
    return false;
  }
  return voicePlayChunk(name, pe != nullptr, loosePath, rate, (uint32_t)(fileBase + off), (uint32_t)data);
}

// Play up to 6 clips in order. Each clip is loaded and played on its own
// (the rest wait in voicePend), so a prompt only ever needs memory for one
// clip. A tight heap can no longer drop the action word or the timing word.
// A "then in X, turn Y" prompt is 5 clips; the extra clips cost RAM only in
// the small name queue, never a second voice buffer.
static const int VOICE_PROMPT_MAX = 6;
static bool voicePlayN(const char *const *names, int n) {
  voiceErr[0] = 0;
  if (!voiceOn || !sdOk) return false;
  if (M5Cardputer.Speaker.isPlaying()) return false;
  if (voiceContLeft) return false;  // finish the clip that is under way
  if (n > VOICE_PROMPT_MAX) n = VOICE_PROMPT_MAX;
  const char *have[VOICE_PROMPT_MAX];
  int m = 0;
  for (int i = 0; i < n; i++) {
    if (!names[i]) break;
    if (voiceHasClip(names[i])) have[m++] = names[i];
  }
  if (m == 0) {
    if (!voiceHaveClips()) snprintf(voiceErr, sizeof(voiceErr), "No voice.pak in /map");
    else snprintf(voiceErr, sizeof(voiceErr), "No clip %s (%d found)", names[0] ? names[0] : "?", voiceClipCount());
    return false;
  }
  // A new prompt replaces any leftover tail of an older one, but the clip
  // already playing is never cut off.
  voicePendClear();
  if (!voicePlayOne(have[0])) return false;
  for (int i = 1; i < m; i++) voicePendPush(have[i], 2);
  return true;
}

// Play up to 4 clips (old call sites). f1/f2 are kept in the signature and
// are not used.
static bool voicePlay(const char *c1, const char *c2, const char *c3 = nullptr, const char *c4 = nullptr,
                      const char *f1 = nullptr, const char *f2 = nullptr) {
  (void)f1; (void)f2;
  const char *cs[4] = {c1, c2, c3, c4};
  return voicePlayN(cs, 4);
}

// Spoken "continue straight" clip. v_straight is the fixed clip; a_straight
// ("Go straight") is the fallback for old voice packs. The old a_continue
// clip is not used: it ends with the word "for".
static const char *voiceStraightClip() {
  if (voiceHasClip("v_straight")) return "v_straight";
  if (voiceHasClip("a_straight")) return "a_straight";
  return nullptr;
}

// Cycle on a footpath: "Continue along the footpath" instead of "Continue
// straight", so the rider knows to stay on the path through a park.
static const char *voiceStraightClipNav(const NavResult &nav) {
  if (etaMode == 1 && nav.onPath && voiceHasClip("c_along")) return "c_along";
  return voiceStraightClip();
}

// Wording for a shallow turn. All modes say "Keep left/right" (and "Keep
// left at the fork" from the fork clips), so the voice matches the screen
// text "Keep left/right". Old voice packs fall back to "Slight left/right".
// There is no lane data, so the voice never says "Stay in the left/right lane".
static const char *voiceKeepClip(int kind) {
  bool left = (kind == NAV_SLIGHT_L || kind == NAV_SHARP_L);
  if (left && voiceHasClip("a_keep_l")) return "a_keep_l";
  if (!left && voiceHasClip("a_keep_r")) return "a_keep_r";
  return left ? "a_slight_l" : "a_slight_r";
}

static const char *voiceTurnClip(int kind) {
  switch (kind) {
    case NAV_SLIGHT_L: return voiceKeepClip(kind);
    case NAV_SLIGHT_R: return voiceKeepClip(kind);
    case NAV_LEFT: return "a_left";
    case NAV_RIGHT: return "a_right";
    case NAV_SHARP_L: return "a_sharp_l";
    case NAV_SHARP_R: return "a_sharp_r";
    case NAV_UTURN: return "a_uturn";
    default: return nullptr;
  }
}

// Fork and path hints use the extra context clips when they exist.
// Turning onto a footpath says "Turn right onto the footpath" in one clip,
// so every prompt (intro, advance, at the turn) names the path.
static const char *voiceActionClip(int kind, uint8_t ctx) {
  if (ctx == CTX_SLIGHT) {
    if (kind == NAV_SLIGHT_L && voiceHasClip("a_slight_l")) return "a_slight_l";
    if (kind == NAV_SLIGHT_R && voiceHasClip("a_slight_r")) return "a_slight_r";
  }
  if (ctx == CTX_FORK) {
    if (kind == NAV_SLIGHT_L && voiceHasClip("c_fork_l")) return "c_fork_l";
    if (kind == NAV_SLIGHT_R && voiceHasClip("c_fork_r")) return "c_fork_r";
  }
  if (ctx == CTX_ENTER_PATH) {
    const char *pc = nullptr;
    if (kind == NAV_LEFT) pc = "c_path_l";
    else if (kind == NAV_RIGHT) pc = "c_path_r";
    else if (kind == NAV_SHARP_L) pc = "c_path_sl";
    else if (kind == NAV_SHARP_R) pc = "c_path_sr";
    if (pc && voiceHasClip(pc)) return pc;
  }
  return voiceTurnClip(kind);
}

// Say "then <next turn>" only when another turn follows soon (metres).
// About 15 s of travel in each mode: Walk 20 m, Cycle 60 m, Drive 150 m.
static double voiceThenM() { return etaMode == 0 ? 20.0 : (etaMode == 1 ? 60.0 : 150.0); }
// Furthest gap for the "then in <distance>" prompt. Up to about 2 miles
// (Walk and Cycle) or 3 miles (Drive). Beyond that, say just "then <turn>".
static double voiceThenFarM() { return etaMode == 2 ? 5000.0 : 3500.0; }
// Distance for the advance prompt. Walk: fixed 100 yards. Cycle and Drive:
// about the same time ahead at the current speed, clamped per mode.
static double voiceAdvanceM() {
  if (etaMode == 0) return 91.0;
  double sp = motion.live() ? (double)motion.speedKmh() / 3.6 : 0.0;
  if (sp < 0.5) return etaMode == 1 ? 140.0 : 200.0;
  double m = etaMode == 1 ? sp * 18.0 : sp * 9.0;
  double lo = etaMode == 1 ? 90.0 : 120.0;
  double hi = etaMode == 1 ? 220.0 : 250.0;
  if (m < lo) m = lo; else if (m > hi) m = hi;
  return m;
}
// Close prompt distance for Cycle and Drive. Keep it close enough that the
// distance phrase does not sound like the maneuver should happen immediately.
// Walk keeps its single advance prompt.
static double voiceCloseM() { return etaMode == 1 ? 35.0 : (etaMode == 2 ? 70.0 : 0.0); }

// Spoken distance clips by bucket. "d" = "In X", "f" = "for X".
static const char *DUK[] = {nullptr, "d_20y", "d_30y", "d_50y", "d_100y", "d_150y", "d_200y", "d_300y", "d_400y", "d_500y", "d_600y", "d_700y", "d_800y", "d_900y", "d_1000y", "d_halfm", "d_1m", "d_2m", "d_5m", "d_10m"};
static const char *FUK[] = {nullptr, "f_20y", "f_30y", "f_50y", "f_100y", "f_150y", "f_200y", "f_300y", "f_400y", "f_500y", "f_600y", "f_700y", "f_800y", "f_900y", "f_1000y", "f_halfm", "f_1m", "f_2m", "f_5m", "f_10m"};
static const char *DMET[] = {nullptr, "d_20", "d_30", "d_50", "d_100", "d_150", "d_200", "d_300", "d_400", "d_500", "d_600", "d_700", "d_800", "d_900", "d_1k", "d_2k", "d_5k", "d_10k"};
static const char *FMET[] = {nullptr, "f_20", "f_30", "f_50", "f_100", "f_150", "f_200", "f_300", "f_400", "f_500", "f_600", "f_700", "f_800", "f_900", "f_1k", "f_2k", "f_5k", "f_10k"};

// Distance clip for a bucket. If the exact clip is missing (an old voice
// pack), use the nearest one that exists, so a prompt never loses its
// distance and never stops at "for".
static const char *voiceBucketClip(int b, bool forClip) {
  if (b <= 0) return nullptr;
  const char **T = ukUnits ? (forClip ? FUK : DUK) : (forClip ? FMET : DMET);
  int maxB = ukUnits ? 19 : 17;
  if (b > maxB) b = maxB;
  if (T[b] && voiceHasClip(T[b])) return T[b];
  for (int off = 1; off <= maxB; off++) {
    if (b - off >= 1 && T[b - off] && voiceHasClip(T[b - off])) return T[b - off];
    if (b + off <= maxB && T[b + off] && voiceHasClip(T[b + off])) return T[b + off];
  }
  return nullptr;
}

// Map a distance in metres to a spoken distance bucket. The same bucket
// number drives "In X" prompts, "for X" straight prompts and reminders.
static int voiceBucket(double d, const char **dc, const char **fc) {
  int b;
  if (d < turnNowM()) b = 0;
  else if (ukUnits) {
    // UK: 20/30 yards near the turn, then 50/100 yard steps to 1000 yards, then miles.
    if (d < 23.0) b = 1;
    else if (d < 38.0) b = 2;
    else if (d < 55.0) b = 3;
    else if (d < 110.0) b = 4;
    else if (d < 185.0) b = 5;
    else if (d < 275.0) b = 6;
    else if (d < 365.0) b = 7;
    else if (d < 455.0) b = 8;
    else if (d < 545.0) b = 9;
    else if (d < 640.0) b = 10;
    else if (d < 730.0) b = 11;
    else if (d < 820.0) b = 12;
    else if (d < 910.0) b = 13;
    else if (d < 1250.0) b = 14;   // 1000 yards
    else if (d < 2500.0) b = 16;   // 1 mile
    else if (d < 5500.0) b = 17;   // 2 miles
    else if (d < 11000.0) b = 18;  // 5 miles
    else b = 19;                   // 10 miles
  } else {
    // Metric: 20/30 metres near the turn, then 50 m steps to 900 m, then kilometres.
    if (d < 23.0) b = 1;
    else if (d < 38.0) b = 2;
    else if (d < 55.0) b = 3;
    else if (d < 110.0) b = 4;
    else if (d < 185.0) b = 5;
    else if (d < 240.0) b = 6;
    else if (d < 340.0) b = 7;
    else if (d < 440.0) b = 8;
    else if (d < 540.0) b = 9;
    else if (d < 640.0) b = 10;
    else if (d < 740.0) b = 11;
    else if (d < 840.0) b = 12;
    else if (d < 940.0) b = 13;
    else if (d < 1500.0) b = 14;   // 1 km
    else if (d < 3500.0) b = 15;   // 2 km
    else if (d < 7500.0) b = 16;   // 5 km
    else b = 17;                   // 10 km
  }
  if (dc) *dc = b == 0 ? nullptr : (ukUnits ? DUK[b] : DMET[b]);
  if (fc) *fc = b == 0 ? nullptr : (ukUnits ? FUK[b] : FMET[b]);
  return b;
}

// Clips for the second turn in a "then ..." prompt: "then <turn>" or
// "then in <distance>, <turn>". gapM is the distance from the first turn to
// the next one, so the distance stays true while the user walks to the first
// turn. A gap under 5 m gets no distance (the turns are almost one move).
// Near gaps of 5-15 m say "In ten yards/metres" when that clip exists.
static int voiceThenClips(const char *act2, double gapM, const char *out[3]) {
  if (!act2 || !voiceHasClip("a_then")) return 0;
  out[0] = "a_then";
  int n = 1;
  const char *d2 = nullptr;
  if (gapM >= 5.0 && gapM < 15.0) {
    const char *ten = ukUnits ? "d_10y" : "d_10";
    if (voiceHasClip(ten)) d2 = ten;
  }
  if (!d2 && gapM > 0.0 && gapM <= voiceThenFarM()) {
    int b2 = voiceBucket(gapM, nullptr, nullptr);
    if (b2 > 0) d2 = voiceBucketClip(b2, false);
  }
  if (d2) out[n++] = d2;
  out[n++] = act2;
  return n;
}

// Say a prompt, but never say the same clips again within a few seconds.
// This stops GPS jitter from repeating a prompt (the user hears one prompt
// per turn). Tap / R sets voiceForceDup to repeat on purpose.
static bool voiceSayN(const char *const *cs, int n) {
  char key[128];
  int k = 0;
  key[0] = 0;
  for (int i = 0; i < n && cs[i]; i++) {
    int w = snprintf(key + k, sizeof(key) - (size_t)k, "%s%s", i ? "|" : "", cs[i]);
    if (w < 0) break;
    if (w >= (int)(sizeof(key) - (size_t)k)) { k = (int)sizeof(key) - 1; break; }
    k += w;
  }
  uint32_t now = millis();
  // The same wording twice for the same turn is a repeat (a cluster boundary
  // made the guidance flick to another turn and back for a moment): block it
  // for longer. Same wording for a different turn stays short.
  if (!voiceForceDup) {
    for (int h = 0; h < VOICE_HIST_N; h++) {
      if (!voiceHistSig[h][0] || strcmp(key, voiceHistSig[h]) != 0) continue;
      // Identical wording on another turn is a valid new instruction,
      // especially for back-to-back turns. Dedup only within the same node.
      uint32_t win = (voiceSayTurn == voiceHistTurn[h]) ? 25000u : 0u;
      if ((uint32_t)(now - voiceHistMs[h]) < win) return true;  // already said this just now
    }
  }
  if (!voicePlayN(cs, n)) return false;
  snprintf(voiceHistSig[voiceHistNext], sizeof(voiceHistSig[0]), "%s", key);
  voiceHistTurn[voiceHistNext] = voiceSayTurn;
  voiceHistMs[voiceHistNext] = now;
  voiceHistNext = (voiceHistNext + 1) % VOICE_HIST_N;
  snprintf(voiceLastSig, sizeof(voiceLastSig), "%s", key);
  voiceLastSigMs = now;
  return true;
}

// Say up to 4 clips (old call sites). f1/f2 are kept in the signature and
// are not used.
static bool voiceSay(const char *c1, const char *c2, const char *c3 = nullptr, const char *c4 = nullptr,
                     const char *f1 = nullptr, const char *f2 = nullptr) {
  (void)f1; (void)f2;
  const char *cs[4] = {c1, c2, c3, c4};
  return voiceSayN(cs, 4);
}

// A timed prompt ("In 100 yards." then "Turn right."). Clips stream one at
// a time, so there is no split or fallback path to lose a word.
static bool voiceSayTimed(const char *first, const char *when, uint32_t now) {
  (void)now;
  if (!first || !when) return voiceSay(first, when);
  return voiceSay(first, when, nullptr, nullptr, first, when);
}

// "..., then <next action>" when another turn follows soon. The four clips
// stream one by one; when there is no "then" clip, say the plain prompt.
static bool voiceSayThen(const char *lead1, const char *lead2, const char *next,
                         const char *fallback1, const char *fallback2, uint32_t now,
                         bool queueThenOnFallback = true) {
  (void)now; (void)queueThenOnFallback;
  if (!next || !voiceHasClip("a_then")) return voiceSay(fallback1, fallback2);
  return voiceSay(lead1, lead2, "a_then", next);
}

// Spoken ETA: "Estimated arrival time" then "twelve minutes" (or "about one
// hour"). Two steps, one clip at a time: a 34 KB one-piece prompt can fail to
// fit in the free RAM just after routing, and the old fallback then played
// only "Estimated arrival time" and stopped. One clip needs at most 21 KB.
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
  if (!voiceOn || activeRoute.size() < 2 || voiceEtaNext < 0) return;
  // A straight-line fallback is not a safe turn-by-turn route. Do not give an
  // ETA as if it were a connected road route.
  if (!activeRouteIsStreet || routeVoiceSuspended) { voiceEtaNext = -1; voiceEtaForce = false; return; }
  uint32_t now = millis();
  if (M5Cardputer.Speaker.isPlaying()) return;
  // A walking route can replan more than once from noisy GPS. Each replan
  // asked for the ETA again, so the device said "Estimated arrival time"
  // over and over. Say it at most once a minute unless the user asks.
  if (voiceEtaNext == 0 && !voiceEtaForce && voiceEtaLastMs &&
      (uint32_t)(now - voiceEtaLastMs) < 60000u) {
    voiceEtaNext = -1;
    return;
  }
  if (voiceEtaNext == 0 && now - voiceLastMs < 2200) return;
  if (voiceEtaNext == 1 && now - voiceLastMs < 350) return;
  // Stage 1 finishes an ETA already started above; only suppress starting a
  // new ETA near arrival. Otherwise voiceTick stays blocked forever at <12 m.
  if (voiceEtaNext == 0 && nav.remainM < 12.0) return;
  if (voiceEtaNext == 0) {
    // Do not start the ETA just before a turn prompt.
    if (!voiceEtaForce && nav.kind != NAV_STRAIGHT && nav.kind != NAV_NONE && nav.kind != NAV_ARRIVE &&
        nav.turnM < turnNowM() + 25.0) return;
    if (!voiceHasClip("a_eta")) { voiceEtaNext = -1; voiceEtaForce = false; return; }
    if (voicePlay("a_eta", nullptr, nullptr, nullptr, "a_eta", nullptr)) {
      voiceEtaNext = 1;  // say the time when this clip ends
      voiceEtaLastMs = now;
      voiceLastMs = now;
    } else if (voiceErr[0]) {
      voiceEtaNext = -1; voiceEtaForce = false;
      showToast(voiceErr);
    }
    return;
  }
  // Stage 1: always finish the sentence, even if a turn comes up now.
  int m = nav.etaMin;
  if (m < 1) m = 1;
  char nm[8];
  voiceEtaClip(m, nm, sizeof(nm));
  if (!voiceHasClip(nm)) { voiceEtaNext = -1; voiceEtaForce = false; return; }
  if (voicePlay(nm, nullptr, nullptr, nullptr, nm, nullptr)) {
    voiceEtaNext = -1;  // one time only
    voiceEtaForce = false;
    voiceLastMs = now;
  } else if (voiceErr[0]) {
    voiceEtaNext = -1;
    voiceEtaForce = false;
    showToast(voiceErr);
  }
}

// Say when GPS is lost or connected, for a user with the device in a pocket.
// Only while a route is active and only with real GPS (not the simulator).
// Wait 8 s before "lost" so a short tunnel or a noisy fix does not talk.
static void gpsVoiceTick(uint32_t now) {
  static bool armed = false;
  static bool lostSaid = false;
  static bool needOn = false;
  static uint32_t noFixMs = 0;
  static uint32_t lastMs = 0;
  if (!voiceOn || activeRoute.size() < 2 || simOn) {
    armed = false; lostSaid = false; needOn = false; noFixMs = 0;
    return;
  }
  if ((uint32_t)(now - lastMs) < 500u) return;
  lastMs = now;
  if (!armed) {
    armed = true;
    bool fresh = motion.gpsFresh();
    noFixMs = fresh ? 0 : now;
    needOn = !fresh;  // say "connected" when the first fix arrives
    lostSaid = false;
    return;
  }
  if (motion.gpsFresh()) {
    noFixMs = 0;
    if (!needOn) return;
    if (M5Cardputer.Speaker.isPlaying()) return;
    if (voiceHasClip("gps_on") && voicePlay("gps_on", nullptr, nullptr, nullptr, "gps_on", nullptr)) {
      voiceLastMs = now;
      needOn = false;
      lostSaid = false;
    }
    return;
  }
  if (!noFixMs) noFixMs = now;
  if (lostSaid || (uint32_t)(now - noFixMs) < 8000u) return;
  if (M5Cardputer.Speaker.isPlaying()) return;
  if (voiceHasClip("gps_lost") && voicePlay("gps_lost", nullptr, nullptr, nullptr, "gps_lost", nullptr)) {
    voiceLastMs = now;
    lostSaid = true;
    needOn = true;
  }
}

// True when the result is a manoeuvre that deserves the turn-done beep.
static bool navBeepWorthy(const NavResult &n) {
  if (n.kind == NAV_NONE || n.kind == NAV_ARRIVE) return false;
  if (n.kind == NAV_STRAIGHT) return n.ctx != CTX_NONE;
  return true;
}

// Called before the voice prompts: when a turn has just been passed, beep
// once the speaker is free. The voice tick waits for this beep, so the user
// hears the chime first and then "Continue straight for ...".
static void navBeepTick(uint32_t now) {
  if (!voiceOn || !activeRouteIsStreet || routeVoiceSuspended || activeRoute.size() < 2 || !motion.live() || !motion.gpsFresh()) { navBeepPending = 0; return; }
  NavResult bn = computeNav(motion.lat(), motion.lon(), true);
  int curTurn = navBeepWorthy(bn) ? bn.turnId : -1;
  if (curTurn != navBeepTurnId) {
    // +1: the next turn can replace this one when we are on the segment that
    // ends at the turn node (0-1 m before it). Then navProgSeg is still the
    // previous segment. Without +1 the confirmation beep is skipped.
    if (navBeepTurnId >= 0 && navProgSeg + 1 >= navBeepTurnId) {
      navBeepPending = 1;
      // Give the GPS a moment to settle after a turn before checking off-route.
      if ((int32_t)(now + 8000 - offRouteHoldMs) > 0) offRouteHoldMs = now + 8000;
    }
    navBeepTurnId = curTurn;
  }
  if (navBeepPending && !M5Cardputer.Speaker.isPlaying()) {
    // A very short tone can be lost when the speaker amp is asleep: set the
    // volume, wait a little, then play a clear 110 ms tone.
    M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
    delay(25);
    M5Cardputer.Speaker.tone(1900, 110);
    navBeepPending = 0;
    navBeepDoneMs = millis();
  }
}

// Play the next clip of a prompt that is already under way. Returns true
// while the caller must not start a new prompt. A started prompt always
// finishes its clips, even when the user passes the turn during it; only a
// "for X" tail from a straight leg is dropped when the leg ends.
static bool voicePendTick(const NavResult &nav, uint32_t now) {
  // A long clip continues in chunks until its end. A clip that has already
  // started always finishes, like a full prompt did before. Chunks are
  // queued ahead on the speaker, so this only needs to refill a free half
  // buffer; when all bytes are queued, wait below for the sound to end.
  if (voiceContLeft) {
    voiceContTick(now);
    if (voiceContLeft) return true;
  }
  if (voicePendN == 0) return false;
  if (!voiceOn || !activeRouteIsStreet || routeVoiceSuspended || nav.kind == NAV_ARRIVE) {
    voicePendClear();
    return false;
  }
  if (voicePendKind[0] == 0 && !(nav.kind == NAV_STRAIGHT && nav.ctx == CTX_NONE)) {
    voicePendClear();
    return false;
  }
  if ((uint32_t)(now - voicePendMs) > 25000u) {
    voicePendClear();
    return false;
  }
  if (M5Cardputer.Speaker.isPlaying()) return true;
  char nc[24];
  snprintf(nc, sizeof(nc), "%s", voicePend[0]);
  for (int i = 1; i < voicePendN; i++) {
    memcpy(voicePend[i - 1], voicePend[i], sizeof(voicePend[0]));
    voicePendKind[i - 1] = voicePendKind[i];
  }
  voicePendN--;
  voicePendMs = now;
  if (voicePlayOne(nc)) voiceLastMs = now;
  else {
    if (voiceErr[0]) showToast(voiceErr);
    voicePendClear();
  }
  return true;
}

static void voiceTick(const NavResult &nav) {
  if (!voiceOn) return;
  uint32_t now = millis();
  voiceSayTurn = nav.turnId;
  // A failed graph search leaves a direct line on the map for orientation,
  // but it is not safe spoken navigation. The routing failure tone is the
  // only guidance cue available without adding a new voice clip.
  if (!activeRouteIsStreet || routeVoiceSuspended) {
    voicePendClear();
    voiceEtaNext = -1;
    voiceEtaForce = false;
    return;
  }
  // Finish a prompt that is already being spoken before starting a new one.
  // This must run before the ETA wait, so a long clip can finish its chunks.
  if (voicePendTick(nav, now)) return;
  // Wait for the ETA time clip: nothing may come between "Estimated arrival
  // time" and the time itself.
  if (voiceEtaNext == 1) return;
  int kind = nav.kind;
  // A straight instruction with a context (cross, straight into/out of a path).
  bool ctxNav = (kind == NAV_STRAIGHT && nav.ctx != CTX_NONE);
  if (kind == NAV_NONE) { voiceLastKind = kind; return; }
  if (kind == NAV_ARRIVE) {
    voiceAlmost = false;
    voicePendClear();
    if (voiceLastKind != NAV_ARRIVE && now - voiceLastMs > 1500) {
      const char *clip = destSide < 0 ? "a_dest_left" : (destSide > 0 ? "a_dest_right" : "a_arrive");
      if (!voiceHasClip(clip)) clip = "a_arrive";
      if (voiceSay(clip, nullptr, nullptr, nullptr, clip, nullptr)) {
        voiceLastKind = NAV_ARRIVE; voiceLastBucket = 0; voiceLastTurn = -1; voiceLastMs = now;
      } else if (voiceErr[0]) showToast(voiceErr);
    }
    return;
  }
  // Reassure at a real straight-through intersection. Announce once as it
  // approaches, then let ordinary turn prompts resume without repeating it.
  double straightNoticeM = etaMode == 0 ? 18.0 : (etaMode == 1 ? 35.0 : 60.0);
  if (nav.straightJunctionId >= 0 && nav.straightJunctionId != voiceStraightJunctionLast &&
      nav.straightJunctionM <= straightNoticeM && nav.straightJunctionM > 5.0 &&
      now - voiceLastMs >= 2500 && !M5Cardputer.Speaker.isPlaying()) {
    const char *straight = voiceStraightClipNav(nav);
    if (straight && voiceSay(straight, nullptr, nullptr, nullptr, straight, nullptr)) {
      voiceStraightJunctionLast = nav.straightJunctionId;
      voiceLastMs = now;
      return;
    }
  }
  // Route start: say "Head north" once, like Google Maps, but only when the
  // direction is really known (GPS course or gyro, while moving) and the
  // first turn is not already close.
  // Only at route start: before any other prompt has been spoken.
  if (!voiceHeadDone && voiceLastKind < 0 && now - voiceLastMs >= 1500 && nav.turnM > 30.0) {
    if (motion.live() && motion.haveHeading() && motion.speedKmh() >= 2.5f) {
      static const char *HCL[8] = {"h_n", "h_ne", "h_e", "h_se", "h_s", "h_sw", "h_w", "h_nw"};
      int hi = (int)floorf((motion.headingDeg() + 22.5f) / 45.0f) & 7;
      const char *hc = HCL[hi];
      if (!voiceHasClip(hc)) voiceHeadDone = true;
      else if (!M5Cardputer.Speaker.isPlaying()) {
        if (voiceSay(hc, nullptr, nullptr, nullptr, hc, nullptr)) {
          voiceLastMs = now; voiceHeadDone = true;
          return;
        } else if (voiceErr[0]) showToast(voiceErr);
      }
    }
  }
  // One gentle warning just before the end, once the last turn is done.
  double warnM = etaMode == 0 ? 70.0 : (etaMode == 1 ? 140.0 : 300.0);
  if (nav.remainM > warnM + 200.0) voiceAlmost = false;
  if (kind == NAV_STRAIGHT && !ctxNav && !voiceAlmost && nav.remainM <= warnM && nav.remainM > 12.0) {
    if (now - voiceLastMs >= 1500) {
      const char *c = voiceHasClip("a_almost") ? "a_almost"
                      : (destSide < 0 ? "a_dest_left" : (destSide > 0 ? "a_dest_right" : "a_arrive"));
      if (!voiceHasClip(c)) c = "a_arrive";
      if (voiceSay(c, nullptr, nullptr, nullptr, c, nullptr)) {
        voiceAlmost = true; voiceLastMs = now;
        voiceLastKind = NAV_STRAIGHT; voiceLastBucket = 0;
        return;
      }
    }
  }
  if (kind == NAV_STRAIGHT && !ctxNav) {
    // No turn ahead: say the straight leg once (route start, or after the last
    // turn), then a distance update every 45 s (Walk) / 60 s (Cycle) / 90 s
    // (Drive) so an earpiece user is not left in silence for a long time.
    // Keep voiceLastTurn for the last maneuver: if noisy matching briefly
    // shows the same upcoming turn again, it must not count as a new turn.
    bool newTurn = (voiceLastKind != NAV_STRAIGHT);
    if (voiceLastKind >= 0 && (navBeepPending || (int32_t)(now - navBeepDoneMs) < 350)) return;
    if (now - voiceLastMs < 1200) return;
    int sb = voiceBucket(nav.remainM, nullptr, nullptr);
    uint32_t remindMs = etaMode == 0 ? 40000u : (etaMode == 1 ? 50000u : 60000u);
    if (!newTurn) {
      if (now - voiceLastMs < remindMs || nav.remainM < 80.0) return;
      // Do not say the same distance twice in a row; wait for the next bucket.
      if (sb == voiceLastBucket && now - voiceLastMs < 2 * remindMs) return;
    }
    const char *base = voiceStraightClipNav(nav);
    if (!base) return;
    const char *fc = voiceBucketClip(sb, true);
    // Every straight instruction includes either a remaining distance or
    // "now" near the destination. voiceSayTimed splits clips if RAM is tight.
    bool played = (fc && nav.remainM > 45.0)
                    ? voiceSayTimed(base, fc, now)
                    : voiceSayTimed(base, "d_now", now);
    if (played) {
      voiceLastKind = NAV_STRAIGHT; voiceLastBucket = sb; voiceLastMs = now;
    } else if (voiceErr[0]) showToast(voiceErr);
    return;
  }
  const char *act;
  if (kind == NAV_STRAIGHT) {
    if (nav.ctx == CTX_ENTER_PATH) act = voiceHasClip("c_footpath") ? "c_footpath" : "a_straight";
    else if (nav.ctx == CTX_TO_ROAD) act = voiceHasClip("c_to_road") ? "c_to_road" : "a_straight";
    else if (nav.ctx == CTX_CROSS) act = voiceHasClip("c_cross") ? "c_cross" : "a_straight";
    else if (nav.ctx == CTX_MID) act = voiceHasClip("c_midpath") ? "c_midpath" : (voiceHasClip("c_footpath") ? "c_footpath" : "a_straight");
    else act = "a_straight";
  } else act = voiceActionClip(kind, nav.ctx);
  if (!act) return;
  double d = nav.turnM;
  // A new turn is a new turn vertex (two lefts in a row count). Use the
  // route node, not the kind word: if GPS noise switches the same junction
  // between "turn" and "keep" (or a brief straight), the prompt stage is
  // kept, so the same advance/now prompt is not spoken again.
  bool newTurn = (nav.turnId >= 0) ? (nav.turnId != voiceLastTurn)
                                   : ((kind != voiceLastKind) || (nav.turnId != voiceLastTurn));
  if (newTurn) {
    // The preceding prompt may already have named this turn after "then".
    // Keep its at-turn cue, but skip a duplicate advance announcement.
    voiceStage = (nav.turnId >= 0 && nav.turnId == voiceAnnouncedTurn) ? 2 : 0;
    if (voiceStage == 2) voiceAnnouncedTurn = -1;
  }
  // Prompts wait for each other: never stop a clip that is still playing.
  // A new turn prompt is retried on the next tick when the speaker is free.
  // After a turn is passed: let the beep finish first, then speak.
  if (newTurn && voiceLastKind >= 0 && (navBeepPending || (int32_t)(now - navBeepDoneMs) < 350)) return;
  if (now - voiceLastMs < 1200) return;
  if (d > 20000.0) {
    // The next turn is far away: include the distance in the opening prompt.
    if (!newTurn) return;
    const char *clip = voiceStraightClipNav(nav);
    int longBucket = voiceBucket(d, nullptr, nullptr);
    const char *longFor = voiceBucketClip(longBucket, true);
    if (clip && longFor && voiceSayTimed(clip, longFor, now)) {
      voiceLastKind = kind; voiceLastBucket = 0; voiceLastTurn = nav.turnId; voiceLastMs = now; voiceStage = 1;
    }
    return;
  }
  int bucket = voiceBucket(d, nullptr, nullptr);
  // Crossing a road needs a little more warning than an ordinary turn. The
  // normal walking NOW threshold is only 5 m while moving; in route simulation
  // that made "Cross the road" arrive almost at the crossing itself.
  if (ctxNav && nav.ctx == CTX_CROSS) {
    double crossNowM = etaMode == 0 ? 18.0 : 28.0;
    if (d < crossNowM) bucket = 0;
  }
  bool keep = (kind == NAV_SLIGHT_L || kind == NAV_SLIGHT_R) && nav.ctx != CTX_SLIGHT;
  const char *dclip = voiceBucketClip(bucket, false);
  const char *fclip = voiceBucketClip(bucket, true);
  // Never play a maneuver without its timing word. If a custom or incomplete
  // voice pack lacks the required clip, wait for an available distance cue
  // instead of emitting an ambiguous bare "Turn right".
  if ((bucket > 0 && !dclip) || (bucket == 0 && !voiceHasClip("d_now"))) return;
  // Name the next maneuver too, with its distance when it is known:
  // "Turn left, then in 10 yards, make a sharp right." Close turns keep the
  // short "then <turn>" wording. Farther turns (up to voiceThenFarM) give a
  // real distance, so the walker can plan ahead.
  const char *act2 = nullptr;
  const char *thenClips[3] = {nullptr, nullptr, nullptr};
  int thenN = 0;
  if (nav.nextKind > NAV_NONE && nav.nextKind < NAV_ARRIVE && nav.nextM > 0.0 && nav.nextId != nav.turnId) {
    if (nav.nextKind == NAV_STRAIGHT && nav.nextCtx == CTX_CROSS && voiceHasClip("c_cross"))
      act2 = "c_cross";
    else if (nav.nextKind == NAV_STRAIGHT && nav.nextCtx == CTX_MID && voiceHasClip("c_midpath"))
      act2 = "c_midpath";
    else {
      act2 = voiceActionClip(nav.nextKind, nav.nextCtx);
      if (!act2) act2 = voiceTurnClip(nav.nextKind);
    }
    thenN = voiceThenClips(act2, nav.nextM, thenClips);
  }
  // Do not say "Cross the road, then cross the road" for a dual carriageway:
  // the second road gets its own prompt when the route reaches it.
  if (act && act2 && !strcmp(act, "c_cross") && !strcmp(act2, "c_cross")) thenN = 0;
  bool then = thenN > 0;
  double advD = voiceAdvanceM();
  bool isPathClip = strncmp(act, "c_path_", 7) == 0;
  // 1. One clear summary right after the last turn (or at the route start):
  //    "Continue straight, for 300 yards, then turn right."
  //    Only when the turn is well beyond the advance notice. A short gap to
  //    the next turn gets the advance notice alone, so nothing is repeated.
  if (voiceStage == 0 && newTurn && d > advD * 1.8) {
    const char *sc = voiceStraightClipNav(nav);
    if (fclip && sc && voiceHasClip("a_then")) {
      // Low-RAM fallback: "In X, turn right." (a complete phrase).
      if (!voiceSayThen(sc, fclip, act, dclip, act, now, false)) { if (voiceErr[0]) showToast(voiceErr); return; }
      voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now;
      voiceStage = 1;
      return;
    }
    voiceStage = 1;  // no intro clips: wait for the advance notice
  }
  // 1b. Long leg: a gentle distance update now and then (Walk 45 s, Cycle 60 s,
  //     Drive 90 s) with the fresh distance, so an earpiece user is never left
  //     in silence for minutes and knows the turn is still coming.
  if (voiceStage == 1 && !newTurn && d > advD) {
    uint32_t remindMs = etaMode == 0 ? 40000u : (etaMode == 1 ? 50000u : 60000u);
    if (now - voiceLastMs < remindMs) return;
    // Do not say the same distance twice in a row; wait for the next bucket.
    if (bucket == voiceLastBucket && now - voiceLastMs < 2 * remindMs) return;
    const char *sc = voiceStraightClipNav(nav);
    if (fclip && sc) {
      // When the distance bucket did not change after a long wait, add
      // ", then <action>" so the update is not the same sentence again.
      bool ok = (bucket == voiceLastBucket && voiceHasClip("a_then"))
                  ? voiceSayThen(sc, fclip, act, dclip, act, now, false)
                  : voiceSay(sc, fclip, nullptr, nullptr, sc, nullptr);
      if (!ok) { if (voiceErr[0]) showToast(voiceErr); return; }
      voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now;
    }
    return;
  }
  // 2. At the turn.
  if (bucket == 0) {
    if (voiceStage == 3 && !newTurn) return;
    bool played;
    if (then) {
      const char *cs[5] = {"d_now", act, thenClips[0], thenClips[1], thenClips[2]};
      played = voiceSayN(cs, 5);
    } else if (!ctxNav && kind != NAV_STRAIGHT && nav.enterPath && !isPathClip &&
               voiceHasClip("c_footpath") && voiceHasClip("a_then")) {
      // Old voice pack: no "onto the footpath" clip, add it separately.
      played = voiceSayThen("d_now", act, "c_footpath", "d_now", act, now);
    } else {
      // Include the timing even for Keep, crossing and path-entry cues.
      played = voiceSayTimed("d_now", act, now);
    }
    if (!played) { if (voiceErr[0]) showToast(voiceErr); return; }
    voiceLastKind = kind; voiceLastBucket = 0; voiceLastTurn = nav.turnId; voiceLastMs = now; voiceStage = 3;
    // A close next turn was named here: skip its own advance cue. A far next
    // turn still gets its full "In X, turn Y" warning later.
    if (then && nav.nextM <= voiceThenM()) voiceAnnouncedTurn = nav.nextId;
    return;
  }
  // 2b. Close prompt for Cycle and Drive: say the distance again just
  //     before the turn (about 4-12 s ahead), so a missed advance is not a
  //     silent gap until "now". Walk already has a short advance.
  // A crossing already has its own final cue threshold below. A separate
  // cycle/drive close prompt just before that cue would produce two prompts
  // almost back-to-back, especially in the simulator.
  if (voiceStage == 2 && etaMode != 0 && !(ctxNav && nav.ctx == CTX_CROSS) &&
      d <= voiceCloseM() && bucket != voiceLastBucket) {
    bool played;
    played = dclip ? voiceSayTimed(dclip, act, now) : voiceSayTimed("d_now", act, now);
    if (played) {
      voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now; voiceStage = 4;
    } else if (voiceErr[0]) showToast(voiceErr);
    return;
  }
  // 3. Advance notice, once: "In 100 yards, turn right."
  if (voiceStage >= 2) return;
  if (d > advD) return;
  bool played;
  // Last turn before the destination: add "Your destination is on the left/
  // right." when the side is known and the 3 clips fit in one buffer. On a
  // tight heap the 2-clip prompt plays; the arrival prompt still says it.
  const char *destClip = nullptr;
  // Only add "Your destination is on the left/right" to the last turn when
  // the stop is just after it. If there is a long leg after the turn, the
  // side is not known yet (for example 900 yards later), so wait for the
  // arrival prompt instead of saying it at the turn.
  double afterTurnM = nav.remainM - nav.turnM;
  double destSideM = etaMode == 0 ? 45.0 : (etaMode == 1 ? 80.0 : 150.0);
  if (nav.nextKind == NAV_NONE && destSide != 0 && afterTurnM <= destSideM) {
    const char *dc = destSide < 0 ? "a_dest_left" : "a_dest_right";
    if (voiceHasClip(dc)) destClip = dc;
  }
  if (then) {
    const char *cs[5] = {dclip, act, thenClips[0], thenClips[1], thenClips[2]};
    played = voiceSayN(cs, 5);
  }
  else if (destClip)
    played = voiceSay(dclip, act, destClip, nullptr, dclip, act);
  else if (!ctxNav && !isPathClip && nav.enterPath && voiceHasClip("a_then") &&
           (voiceHasClip("c_footpath") || voiceHasClip("a_straight"))) {
    // Old voice pack: "In 100 yards, turn right, then take the footpath."
    const char *pc = voiceHasClip("c_footpath") ? "c_footpath" : "a_straight";
    played = voiceSayThen(dclip, act, pc, dclip, act, now);
  } else if (!ctxNav && nav.ctx == CTX_TO_ROAD && !strcmp(act, "c_to_road") && nav.nextKind > NAV_NONE &&
             nav.nextKind < NAV_ARRIVE && voiceHasClip("a_then")) {
    // Leaving a path for a street: "In 100 yards, follow the path to the
    // road, then turn right."
    const char *na = voiceTurnClip(nav.nextKind);
    if (na) played = voiceSayThen(dclip, "c_to_road", na, dclip, "c_to_road", now);
    else played = voiceSay(dclip, act, nullptr, nullptr, dclip, act);
  } else if (nav.junction && !keep && kind != NAV_STRAIGHT && voiceHasClip("a_next_junction")) {
    // "In 100 yards, turn right at the next junction."
    played = voiceSay(dclip, act, "a_next_junction", nullptr, dclip, act);
  } else {
    played = voiceSay(dclip, act, nullptr, nullptr, dclip, act);
  }
  if (!played) { if (voiceErr[0]) showToast(voiceErr); return; }
  voiceLastKind = kind; voiceLastBucket = bucket; voiceLastTurn = nav.turnId; voiceLastMs = now; voiceStage = 2;
  if (then && nav.nextM <= voiceThenM()) voiceAnnouncedTurn = nav.nextId;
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
  if (nav.ctx == CTX_SLIGHT && nav.kind == NAV_SLIGHT_L) msg = "Slight left";
  else if (nav.ctx == CTX_SLIGHT && nav.kind == NAV_SLIGHT_R) msg = "Slight right";
  else if (nav.ctx == CTX_CROSS) msg = "Cross road";
  else if (nav.kind == NAV_STRAIGHT && nav.ctx == CTX_ENTER_PATH) msg = "Take footpath";
  else if (nav.kind == NAV_STRAIGHT && nav.ctx == CTX_TO_ROAD) msg = "Path to road";
  else if (nav.kind == NAV_STRAIGHT && nav.ctx == CTX_MID) msg = "Middle footpath";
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
    snprintf(lb, sizeof(lb), "then %s %s", navNextName(nav), d2);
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
  else if (!activeRouteIsStreet) { view.setTextColor(H_WARN); view.print("No roads: use Sync app"); }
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
  if (simOn || locMoved) { topBar.setTextColor(C_WARN); topBar.print("SIM"); }
  else if (!alive) { topBar.setTextColor(C_BAD); topBar.print("NoGPS"); }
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
  } else if (page == PAGE_SEARCH && sCount && (sQuery[0] || sNearby || sRecentPlaces) && !sPending) {
    botBar.setTextColor(H_DIM);
    if (sRecentPlaces && !sQuery[0]) printL(searchRoute ? "Enter: route ; . pick  Del: delete" : "Enter: map ; . pick  Del: delete");
    else printL(searchRoute ? "Enter: route   ; . pick   Del: back" : "Enter: map   ; . pick   Del: back");
  } else if (page == PAGE_SEARCH) {
    botBar.setTextColor(H_DIM);
    printL(searchRoute ? "; . pick   Enter go   Del back" : "; . pick   Enter map   Del back");
  } else if (page == PAGE_COORD) {
    botBar.setTextColor(H_DIM);
    if (coordMode == 1) printL("Enter: next   Del: back");
    else printL("Enter: go  Del: del/back  N: coords");
  } else if (page == PAGE_SAVED) {
    botBar.setTextColor(H_DIM);
    printL(savedRenaming ? "Type a name   Enter: save" : "; . pick  R rename  Del: del/back");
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
        case NAV_SLIGHT_L: tn = nav.ctx == CTX_SLIGHT ? "Slight L" : "Keep L"; break;
        case NAV_SLIGHT_R: tn = nav.ctx == CTX_SLIGHT ? "Slight R" : "Keep R"; break;
        case NAV_SHARP_L: tn = "Sharp L"; break;
        case NAV_SHARP_R: tn = "Sharp R"; break;
        case NAV_UTURN: tn = "U-turn"; break;
        case NAV_ARRIVE: tn = destSide < 0 ? "Dest left" : (destSide > 0 ? "Dest right" : "Arrive"); break;
        default:
          tn = nav.ctx == CTX_CROSS ? "Cross" : (nav.ctx == CTX_MID ? "Mid path" :
               (nav.ctx == CTX_ENTER_PATH ? "Path" : (nav.ctx == CTX_TO_ROAD ? "To road" : "Straight")));
          break;
      }
      char td[20], rd[20];
      if (nav.kind == NAV_ARRIVE) td[0] = 0;
      else if (nav.turnM < turnNowM()) strcpy(td, "NOW");
      else fmtDist((float)(nav.turnM / 1000.0), td);
      fmtDist((float)(nav.remainM / 1000.0), rd);
      botBar.setTextColor(activeRouteIsStreet ? 0x07E0 : C_WARN);
      char line[128], out[128];
      if (nav.nextKind > NAV_NONE && nav.nextKind < NAV_ARRIVE) {
        if (nav.kind == NAV_ARRIVE) snprintf(line, sizeof(line), "%s  then %s  %s", tn, navNextName(nav), rd);
        else snprintf(line, sizeof(line), "%s %s  then %s  %s", tn, td, navNextName(nav), rd);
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
  sNearby = true; sRecentPlaces = false; sQuery[0] = 0; sCount = 0; sSearched = false; sPending = false;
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
  showToast(sCount ? "Near you" : (placesOk ? "No places near you" : "No places: use O-NAV Sync"));
  dirty = true;
}
static void openGoTo() {
  // Garmin-style "Where to?" menu: search, coordinates, home, work, recents, saved.
  coordMode = 0; pickForWpt = false; searchRoute = false; sNearby = false; sRecentPlaces = false;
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
    if (idx < pins) strcpy(tag, "PIN");
    else if (idx < recEnd) strcpy(tag, "REC");
    else snprintf(tag, sizeof(tag), "P%d", idx - recEnd + 1);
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
  if (savedRenaming) {
    view.fillSmoothRoundRect(20, 28, SCR_W - 40, 50, 10, H_BG);
    view.drawRoundRect(20, 28, SCR_W - 40, 50, 10, H_ACCENT);
    view.drawRoundRect(21, 29, SCR_W - 42, 48, 9, H_ACCENT);
    view.setTextColor(H_ACCENT);
    view.setCursor(28, 34); view.print("Rename preset");
    char rb[48];
    bool hasBuf = savedRenameBuf[0] != 0;
    const char *shown = savedRenameBuf;
    if (!hasBuf && savedRenameIdx >= 0 && savedRenameIdx < (int)savedLocs.size()) shown = savedLocs[savedRenameIdx].name;
    snprintf(rb, sizeof(rb), "%s%s", shown, hasBuf ? "_" : "");
    fitText(view, rb, SCR_W - 56, rb, sizeof(rb));
    view.setTextColor(hasBuf ? H_TEXT : H_DIM);
    view.setCursor(28, 49); view.print(rb);
    view.setTextColor(H_DIM);
    view.setCursor(28, 65); view.print("Enter: save   Tab: cancel");
  }
}

static void drawMapCard() {
  // Rounded action card shown over the map after Enter.
  const int px = 28, py = 3, pw = SCR_W - 56, ph = 104;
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
  const char *opts[] = {"Route here", "Start here", "Save preset", "Sync point"};
  for (int r = 0; r < 4; r++) {
    int y = py + 18 + r * 17;
    bool sel = r == mapCardSel;
    if (sel) {
      view.fillSmoothRoundRect(px + 6, y, pw - 12, 15, 6, H_ACCENT);
      view.setTextColor(H_BG);
    } else {
      view.fillSmoothRoundRect(px + 6, y, pw - 12, 15, 6, H_PANEL);
      view.setTextColor(H_TEXT);
    }
    view.setCursor(px + 12, y + 4);
    view.print(opts[r]);
    if (sel) { view.setCursor(px + pw - 18, y + 4); view.print(">"); }
  }
  view.setTextColor(H_DIM);
  view.setCursor(px + 9, py + ph - 11);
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
  mapPanned = true;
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
  mapPanned = false;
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
  voiceForceDup = true;  // tap / R: repeat the prompt on purpose
  voiceTick(vn);
  voiceEtaTick(vn);
  voiceForceDup = false;
  if (voiceErr[0]) { showToast(voiceErr); voiceErr[0] = 0; }
}

// Speak one cue now, before a blocking job. Wait for any playing clip first.
static void playVoiceNow(const char *clip, const char *clip2 = nullptr) {
  // Let the current prompt finish before speaking a route/reroute cue. If it
  // takes longer than the short wait, leave it alone and skip this optional
  // cue: cutting off "GPS signal lost" (or a turn instruction) is worse than
  // missing "Routing..." once.
  if (M5Cardputer.Speaker.isPlaying() || voiceContLeft) {
    uint32_t w0 = millis();
    while ((M5Cardputer.Speaker.isPlaying() || voiceContLeft) && millis() - w0 < 2500) {
      gnss.poll(); voiceContTick(millis()); delay(10);
    }
    if (M5Cardputer.Speaker.isPlaying() || voiceContLeft) return;
  }
  voicePendClear();
  if (!voicePlay(clip, clip2)) return;
  voiceLastMs = millis();
  uint32_t t0 = millis();
  while (millis() - t0 < 6000) {
    gnss.poll(); voiceContTick(millis());
    if (M5Cardputer.Speaker.isPlaying() || voiceContLeft) { delay(10); continue; }
    if (voicePendN == 0) break;
    // Start the next queued clip (for example the preset number) now.
    char nc[24];
    snprintf(nc, sizeof(nc), "%s", voicePend[0]);
    for (int i = 1; i < voicePendN; i++) {
      memcpy(voicePend[i - 1], voicePend[i], sizeof(voicePend[0]));
      voicePendKind[i - 1] = voicePendKind[i];
    }
    voicePendN--;
    voicePendMs = millis();
    if (!voicePlayOne(nc)) { voicePendClear(); break; }
    voiceLastMs = millis();
    delay(10);
  }
  voicePendClear();
  delay(70);
  if (!M5Cardputer.Speaker.isPlaying() && !voiceContLeft && voiceBuf) {
    free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0;
    voiceBufBusy[0] = voiceBufBusy[1] = false;
  }
}

static void playRerouteVoice(const char *clip) {
  if (!voiceOn) return;
  if (!clip) clip = "a_rerouting";
  if (!voiceHasClip(clip)) clip = "a_rerouting";
  if (!voiceHasClip(clip)) return;
  playVoiceNow(clip);
}

// Start-of-route cue: "Routing..." or "Rerouting...", with the destination
// when known. destKind: 0 none, 1 home, 2 work, 3 saved preset.
// Old voice packs without the new clips fall back to a_rerouting / silence.
static void playRouteVoice(bool reroute, int destKind, int presetNum) {
  if (!voiceOn) return;
  const char *clip;
  if (destKind == 1) clip = reroute ? "a_rerouting_home" : "a_routing_home";
  else if (destKind == 2) clip = reroute ? "a_rerouting_work" : "a_routing_work";
  else if (destKind == 3) clip = reroute ? "a_rerouting_preset" : "a_routing_preset";
  else clip = reroute ? "a_rerouting" : "a_routing";
  if (!voiceHasClip(clip)) {
    clip = reroute ? "a_rerouting" : "a_routing";
    if (!voiceHasClip(clip)) return;
    destKind = 0;  // no destination word in an old pack
  }
  char nb[8];
  const char *num = nullptr;
  if (destKind == 3 && presetNum >= 1 && presetNum <= 24) {
    snprintf(nb, sizeof(nb), "n_%d", presetNum);
    if (voiceHasClip(nb)) num = nb;
  }
  playVoiceNow(clip, num);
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

static void startRouteTo(double lat, double lon, const char *name, bool sayReroute, int presetNum = 0) {
  (void)sayReroute;  // a new destination is "Routing"; only a live route is "Rerouting"
  // Rerouting means replacing a route that is already active. A fresh
  // destination, or one chosen after arrival, is just Routing.
  bool reroute = activeRoute.size() >= 2;
  // Spoken destination: Home, Work, or a saved preset by its list number.
  int destKind = 0;
  if (strcmp(name, "Home") == 0 && homeValid) destKind = 1;
  else if (strcmp(name, "Work") == 0 && workValid) destKind = 2;
  else if (presetNum >= 1) destKind = 3;
  else {
    for (size_t i = 0; i < savedLocs.size(); i++) {
      if (strcmp(savedLocs[i].name, name) == 0 && fabs(savedLocs[i].lat - lat) < 1e-4 && fabs(savedLocs[i].lon - lon) < 1e-4) {
        destKind = 3; presetNum = (int)i + 1; break;
      }
    }
  }
  mapCard = 0;
  if (!screenOff) {
    showToast(reroute ? "Rerouting..." : "Routing...");
    drawBars();
    showBusy(reroute ? "Rerouting" : "Routing", name);
  }
  playRouteVoice(reroute, destKind, presetNum);  // full clip first, then the routing work
  addRecent(lat, lon, name);
  waypoints.clear();
  Waypoint w = {lat, lon, ""};
  snprintf(w.name, sizeof(w.name), "%s", name);
  waypoints.push_back(w); wptSel = 0; saveWpts();
  voicePendClear();
  voiceAnnouncedTurn = -1;
  voiceStraightJunctionLast = -1;
  voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0; voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
  resetTrip();
  calcRoute(); setReplanFromLen();
  vLat = lat; vLon = lon;
  if (vLevel < 15) vLevel = 16;
  follow = false; page = 0; dirMode = true; dirty = true;
  mapPanned = false;
  showToast(activeRouteIsStreet ? "Route ready!" : routeFailReason);
  routeDoneSound(activeRouteIsStreet);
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
    startRouteTo(savedLocs[i].lat, savedLocs[i].lon, savedLocs[i].name, true, i + 1);
  }
}

// Show a saved preset on the Saved page with the rename box open. Both the
// map card "Save preset" menu and P + 1-9 use this, so they behave the same.
static void openPresetRename(int si) {
  if (si < 0 || si >= (int)savedLocs.size()) return;
  int nn = buildQuickDests(quickBuf, 40);
  savedPageSel = 0;
  for (int i = 0; i < nn; i++) {
    if (strcmp(quickBuf[i].name, savedLocs[si].name) == 0 &&
        fabs(quickBuf[i].lat - savedLocs[si].lat) < 1e-6 &&
        fabs(quickBuf[i].lon - savedLocs[si].lon) < 1e-6) { savedPageSel = i; break; }
  }
  savedPageTop = savedPageSel >= 6 ? savedPageSel - 5 : 0;
  savedRenaming = true; savedRenameIdx = si;
  savedRenameBuf[0] = 0;
  page = PAGE_SAVED;
  dirty = true;
}

static void handleKeys() {
  M5Cardputer.update();
  auto &kb = M5Cardputer.Keyboard;
  static uint32_t pressT = 0, lastRep = 0;
  static uint32_t goLastMs = 0;
  static int goCount = 0;
  // Seconds to wait for the next GO press before running the shortcut.
  // 650 ms was too short: a normal double tap for Work arrived late and
  // started Home instead. 1.6 s is comfortable for an in-pocket double tap.
  const uint32_t GO_WAIT_MS = 1600;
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
  if (goCount && now - goLastMs > GO_WAIT_MS && !M5Cardputer.BtnA.isPressed()) {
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
  // P + 1-9: save the map point as preset 1-9, same as the map card menu:
  // then open the rename box on the Saved page. Not while typing in a field.
  bool typing = page == PAGE_SEARCH || (page == PAGE_COORD && (coordMode == 1 || (coordMode == 2 && savedRenaming))) || (page == PAGE_SAVED && savedRenaming) || (page == 0 && mapCard);
  if (!repeat && presetArmMs) {
    if (now - presetArmMs > 3000 || typing) {
      presetArmMs = 0;
    } else {
      for (char c : st.word) {
        if (c >= '1' && c <= '9') {
          presetArmMs = 0;
          openPresetRename(savePresetAt(c - '1'));
          return;
        }
      }
    }
  }
  // Global menu shortcuts: 1 Explore, 2 Near me, 3 Go to, 4 Saved,
  // 5 Settings, 6 Info. Digits still type normally in input boxes.
  if (!repeat && !(page == PAGE_SEARCH || (page == PAGE_COORD && (coordMode == 1 || (coordMode == 2 && savedRenaming))) || (page == PAGE_SAVED && savedRenaming) || (page == 0 && mapCard))) {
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
            if (len > 0) {
              memcpy(savedLocs[savedSel].name, src, len);
              savedLocs[savedSel].name[len] = 0;
              saveWpts();
            }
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
      if (st.del && !repeat) { coordMode = 0; dirty = true; return; }
      if (st.del) return;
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
    // Del removes a Recent row; on any other row (Home, Work, Saved) it goes back.
    if (st.tab && !repeat) { page = PAGE_HOME; dirty = true; return; }
    int n = buildWhereList();
    if (whereSel >= n) whereSel = n - 1;
    if (whereSel < 0) whereSel = 0;
    if (st.del && !repeat) {
      const WhereItem &it = whereBuf.item[whereSel];
      if (it.src == 1 && it.idx < recents.size()) {
        deleteRecentAt(it.idx);
        showToast("Recent deleted");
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
      else if (sRecentPlaces && sCount && !repeat) {
        int sel = sSel < (int)recents.size() ? sSel : (int)recents.size() - 1;
        if (deleteRecentAt(sel)) {
          openRecentPlaces();
          sSel = sel < sCount ? sel : (sCount ? sCount - 1 : 0);
          sTop = 0;
          showToast("Recent deleted");
        }
      }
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
        // Find (S): show the place on the map, do not route. Routing is Go to,
        // Space, or Enter on a route choice (Go to / Near me).
        const PlaceRec &pr = sRes[sSel];
        gotoResult(pr);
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
      else if ((c == 'w' || c == 'W') && sCount > 0 && (sQuery[0] || sNearby || sRecentPlaces)) {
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
        if (sNearby || sRecentPlaces) { sNearby = false; sRecentPlaces = false; sQuery[0] = 0; sCount = 0; }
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
        voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1; voiceLastMs = 0; voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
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
    if (savedRenaming) {
      if (st.enter && !repeat) {
        if (savedRenameIdx >= 0 && savedRenameIdx < (int)savedLocs.size()) {
          const char *src = savedRenameBuf;
          while (*src == ' ') src++;
          size_t len = strlen(src);
          while (len > 0 && src[len - 1] == ' ') len--;
          if (len > 31) len = 31;
          if (len > 0) {
            char cand[32]; memcpy(cand, src, len); cand[len] = 0;
            int cur = savedRenameIdx, dup = -1;
            for (int i = 0; i < (int)savedLocs.size(); i++)
              if (i != cur && strcmp(savedLocs[i].name, cand) == 0) { dup = i; break; }
            if (dup >= 0) {
              // Typing an existing preset name overrides that preset in place.
              savedLocs[dup].lat = savedLocs[cur].lat;
              savedLocs[dup].lon = savedLocs[cur].lon;
              savedLocs.erase(savedLocs.begin() + cur);
              saveWpts();
              showToast("Preset updated");
            } else {
              memcpy(savedLocs[cur].name, cand, len);
              savedLocs[cur].name[len] = 0;
              saveWpts();
            }
          }
        }
        savedRenaming = false; savedRenameIdx = -1;
        { int nn = buildQuickDests(quickBuf, 40); if (savedPageSel >= nn) savedPageSel = nn ? nn - 1 : 0; }
        dirty = true; return;
      }
      if (st.tab) { savedRenaming = false; savedRenameIdx = -1; dirty = true; return; }
      if (st.del) {
        int len = strlen(savedRenameBuf);
        if (len > 0) savedRenameBuf[len - 1] = 0;
        dirty = true; return;
      }
      for (char ch : st.word) if (!repeat && isprint((unsigned char)ch)) {
        int len = strlen(savedRenameBuf);
        if (len < (int)sizeof(savedRenameBuf) - 1) { savedRenameBuf[len] = ch; savedRenameBuf[len + 1] = 0; }
      }
      dirty = true; return;
    }
    if (st.tab) { page = PAGE_HOME; dirty = true; return; }
    if (st.del && !repeat && n > 0 && savedPageSel < n) {
      const QuickDest &q = quickBuf[savedPageSel];
      int ri = findRecent(q.lat, q.lon, q.name);
      if (ri >= 0) {
        deleteRecentAt(ri);
        showToast("Recent deleted");
        int nn = buildQuickDests(quickBuf, 40);
        if (savedPageSel >= nn) savedPageSel = nn ? nn - 1 : 0;
        dirty = true; return;
      }
      // Saved presets stay, like Home and Work. Del goes back instead.
    }
    if (st.del) { page = PAGE_HOME; dirty = true; return; }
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
      else if ((c == 'r' || c == 'R') && !repeat && n > 0 && savedPageSel < n) {
        // Rename only a saved preset; Home, Work and recents keep their roles.
        int si = -1;
        for (int i = 0; i < (int)savedLocs.size(); i++) {
          if (fabs(savedLocs[i].lat - quickBuf[savedPageSel].lat) < 1e-9 &&
              fabs(savedLocs[i].lon - quickBuf[savedPageSel].lon) < 1e-9 &&
              strncmp(savedLocs[i].name, quickBuf[savedPageSel].name, 31) == 0) { si = i; break; }
        }
        if (si >= 0) {
          savedRenaming = true; savedRenameIdx = si;
          strncpy(savedRenameBuf, savedLocs[si].name, sizeof(savedRenameBuf) - 1);
          savedRenameBuf[sizeof(savedRenameBuf) - 1] = 0;
        } else showToast("Only saved presets can be renamed");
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
  // Del closes the map action card first; only the next Del goes to the menu.
  if (!repeat && st.del && (page == 0 || page == 1 || page == 2 || page == 3) && !(page == 0 && mapCard && !dirMode)) {
    page = PAGE_HOME; dirty = true; return;
  }
  if (page == 0 && mapCard && !dirMode) {
    // Action card over the map: choose what Enter does at this place.
    if ((st.del || st.tab) && !repeat) { mapCard = 0; dirty = true; return; }
    bool go = false;
    for (char c : st.word) {
      if (c == ';' || c == ',' || c == 'w' || c == 'W') { if (mapCardSel > 0) mapCardSel--; }
      else if (c == '.' || c == 's' || c == 'S') { if (mapCardSel < 3) mapCardSel++; }
      else if ((c == '/' || c == 'd' || c == 'D') && !repeat) go = true;
    }
    if (aUp || aLeft) { if (mapCardSel > 0) mapCardSel--; }
    else if (aDown) { if (mapCardSel < 3) mapCardSel++; }
    else if (aRight && !repeat) go = true;
    if (st.enter && !repeat) go = true;
    if (go) {
      if (mapCardSel == 0) {
        char nm[48];
        snprintf(nm, sizeof(nm), "%s", cardName);
        mapCard = 0;
        startRouteTo(cardLat, cardLon, nm, false);
      } else if (mapCardSel == 1) {
        // Moved location: the app treats this map point as my position.
        mapCard = 0;
        startHereFrom(cardLat, cardLon);
      } else if (mapCardSel == 2) {
        // Save this place as a named preset for the Go button, Go to list,
        // and O-NAV Sync. Ask for the name at once on the Saved page.
        mapCard = 0;
        int si = addSavedPreset(cardLat, cardLon, cardName);
        openPresetRename(si);
        dirty = true;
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
      case ';': if (page == 0 && simOn) simSeek(-1000.0); else if (page == 0) panBy(0, -step); break;
      case '.': if (page == 0 && simOn) simSeek(1000.0); else if (page == 0) panBy(0, step); break;
      case ',': if (page == 0 && simOn) simSeek(-100.0); else if (page == 0) panBy(-step * 3 / 2, 0); break;
      case '/': if (page == 0 && simOn) simSeek(100.0); else if (page == 0) panBy(step * 3 / 2, 0); break;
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
          case 'i': case 'I': simToggle(); break;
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
              mapPanned = false;
            } else showToast("No home yet: press J twice");
            break;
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
            if (dirMode) { voiceHeadDone = false; voiceKick = true; }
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
            for (int h = 0; h < VOICE_HIST_N; h++) voiceHistSig[h][0] = 0;
            voiceHistNext = 0;
            if (!voiceOn) {
              M5Cardputer.Speaker.stop();
              voicePendClear();
              voiceEtaNext = -1;
              if (voiceBuf) { free(voiceBuf); voiceBuf = nullptr; voiceBufCap = 0; }
            }
            if (voiceOn && !voiceHaveClips()) showToast("No voice: /map/voice.pak");
            else if (voiceOn) {
              voiceLastKind = -1; voiceLastTurn = -1; voiceAnnouncedTurn = -1;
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
            // Walk and Cycle now use different rules: Cycle follows one-way
            // streets, Walk ignores them. Switching between any two modes
            // needs a new route. Wait 800 ms for more E presses, then replan
            // once for the final mode only when the route profile changed.
            // Replan only when there is a live route. Saved or leftover
            // waypoints with no active route must not start a route by themselves.
            if (!waypoints.empty() && activeRoute.size() >= 2) {
              bool sameFoot = activeRouteMode == etaMode;
              if (sameFoot) {
                modeReplanPending = false;
                voicePendClear();
                voiceAnnouncedTurn = -1;
                voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1;
                voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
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
            volIdx = (volIdx + 1) % VOL_STEPS;
            M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
            saveSettings();
            char t[48];
            snprintf(t, sizeof(t), "Volume: %s (%d/%d)", VOL_NAMES[volIdx], volIdx + 1, VOL_STEPS);
            showToast(t);
            if (VOL_LEVELS[volIdx]) M5Cardputer.Speaker.tone(1800, 100);
            break;
          }
          case 'l': case 'L': {
            // Volume down: one step back through the same list as M.
            volIdx = (volIdx + VOL_STEPS - 1) % VOL_STEPS;
            M5Cardputer.Speaker.setVolume(VOL_LEVELS[volIdx]);
            saveSettings();
            char t[48];
            snprintf(t, sizeof(t), "Volume: %s (%d/%d)", VOL_NAMES[volIdx], volIdx + 1, VOL_STEPS);
            showToast(t);
            if (VOL_LEVELS[volIdx]) M5Cardputer.Speaker.tone(1300, 100);
            break;
          }
          case 'p': case 'P':
            presetArmMs = millis();
            showToast("Save preset: press 1-9");
            dirty = true; break;
          case 's': case 'S': searchRoute = false; searchReturnPage = 0; pickForWpt = false; page = PAGE_SEARCH; openRecentPlaces(); dirty = true; break;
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
  else if (!tilesOk) splash("No tiles: use O-NAV Sync");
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
  simStep(now);  // route simulator (key I): advance the fake position
  handleKeys();
  // The voice buffer stays allocated between prompts (see voicePlay); it is
  // freed before routing or when voice is turned off.
  // Apply a pending travel-mode change after the key presses stop.
  if (modeReplanPending && (int32_t)(millis() - modeReplanDue) >= 0) {
    modeReplanPending = false;
    if (!waypoints.empty() && activeRoute.size() >= 2) {
      // Fast E presses can land back on the same mode.
      if (activeRouteMode == etaMode) {
        voicePendClear();
        voiceAnnouncedTurn = -1;
        voiceLastKind = -1; voiceLastBucket = -1; voiceLastTurn = -1;
        voiceAlmost = false; voiceHeadDone = false; voiceKick = true;
      } else {
        static const char *modeSub[] = {"For walking", "For cycling", "For driving"};
        static const char *modeClip[] = {"a_reroute_walk", "a_reroute_cycle", "a_reroute_drive"};
        showToast("Rerouting...");
        drawBars();
        showBusy("Rerouting", modeSub[etaMode % 3]);
        playRerouteVoice(modeClip[etaMode % 3]);  // full clip first, then the routing work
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
  if (activeRoute.size() >= 2 && motion.live() && motion.gpsFresh() && !simOn) {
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
  // Route checks are heavy on long routes. Run them 2.5 times a second,
  // not every loop tick. A 5 ms loop stays free for keys and the screen.
  static uint32_t lastNavCheckMs = 0;
  bool navDue = (uint32_t)(now - lastNavCheckMs) >= 400;
  if (navDue) lastNavCheckMs = now;
  // The turn-passed beep runs before the voice prompts, so the beep always
  // comes first and the next "Continue straight for ..." line follows it.
  if (navDue) navBeepTick(now);
  gpsVoiceTick(now);
  // Voice works on the map page and in direction mode, even while the screen is off.
  if (screenOff) {
    if (motion.live() && !activeRoute.empty()) {
      static uint32_t lastSleepVoiceMs = 0;
      // Poll faster while a prompt is still streaming its clips.
      uint32_t vEvery = voiceContLeft ? 12u : (voicePendN ? 20u : (simOn ? 100u : 500u));
      if (voiceKick || now - lastSleepVoiceMs > vEvery) {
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
    // Poll faster while a prompt is still streaming its clips.
    uint32_t vEvery = voiceContLeft ? 12u : (voicePendN ? 20u : (simOn ? 100u : 500u));
    if (voiceKick || now - lastMapVoiceMs > vEvery) {
      lastMapVoiceMs = now;
      voiceKick = false;
      NavResult vn = computeNav(motion.lat(), motion.lon(), true);
      voiceTick(vn);
      voiceEtaTick(vn);
      if (voiceErr[0]) { showToast(voiceErr); voiceErr[0] = 0; }
    }
  } else voiceKick = false;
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
  if (navDue && !waypoints.empty() && motion.live() && !activeRoute.empty()) {
    double offM = distToRouteM(motion.lat(), motion.lon());
    static uint32_t offSinceMs = 0, lastReplanMs = 0;
    static bool offWarned = false;
    // Wider off-route limit for noisy city GPS, and no checks just after a
    // new plan (the start position may be from before the slow calculation).
    // Keep the off-route threshold wide enough for ordinary city GPS drift.
    double limitM = etaMode == 0 ? 50.0 : (etaMode == 1 ? 60.0 : 50.0);
    uint32_t confirmMs = etaMode == 0 ? 8000u : 10000u;
    static uint32_t replanGapMs = 45000u;
    // Ignore a poor-accuracy fix for rerouting; wait for a better fix.
    // A 35 m walking limit with 5 s checks replanned again and again on
    // ordinary city GPS jitter, and every replan repeated the prompts/ETA.
    bool goodFix = gnss.fix.hdop <= 4.0f || gnss.fix.hdop > 50.0f;
    bool canReplan = motion.gpsFresh();  // do not replan from dead reckoning
    bool afterPlan = (int32_t)(now - offRouteHoldMs) < 0;
    bool keepOffTimer = offSinceMs && offM > limitM * 0.70 && goodFix && canReplan && !afterPlan;
    // Walk: near the destination pin the route can end at the nearest path,
    // so the last metres to the pin are off the route line. Do not call this
    // off-route or replan to the same path end again and again.
    bool nearPinWalk = etaMode == 0 && pinValid &&
                       geo::distM(motion.lat(), motion.lon(), pinLat, pinLon) <= 250.0;
    if (offM > limitM && goodFix && canReplan && !afterPlan && !nearPinWalk) {
      // Off the route: wait for several good fixes so GPS jitter does not
      // start repeated routing work while the user is moving.
      // from the current position. Old route is kept if replan fails.
      if (!offSinceMs) {
        offSinceMs = now;
        // Warn once that the route was left, before the reroute runs.
        if (voiceOn && voiceHasClip("a_offroute") && !M5Cardputer.Speaker.isPlaying()) {
          if (voicePlay("a_offroute", nullptr)) { voiceLastMs = now; offWarned = true; }
        }
      }
      if (now - offSinceMs > confirmMs && (!lastReplanMs || now - lastReplanMs > replanGapMs)) {
        offSinceMs = 0; offWarned = false;
        bool wasStreet = activeRouteIsStreet;
        showToast("Rerouting...");
        drawBars();
        showBusy("Rerouting", pinName[0] ? pinName : "Destination");
        playRerouteVoice();  // full clip first, then the routing work
        bool replanned = replanRest();
        if (replanned) {
          setReplanFromLen();
          showToast("Route updated");
          lastRouteLat = motion.lat(); lastRouteLon = motion.lon();
          // Routing can take long enough for a walking user to move well
          // beyond the fix used at its start. Give the new route time to
          // settle before considering another automatic replan.
          offRouteHoldMs = millis() + 20000u;
          replanGapMs = 45000u;
        } else if (wasStreet) {
          showToast(routeFailReason[0] ? routeFailReason : "Route failed");
          // A failed plan leaves the old route active. Avoid retrying the
          // same failed search every few seconds while the user keeps going.
          replanGapMs = 60000u;
          offWarned = true;
        } else {
          replanGapMs = 60000u;
          offWarned = true;
        }
        lastReplanMs = millis();  // count the gap from the end of the slow replan
        dirty = true;
      }
    } else if (!keepOffTimer) {
      bool resumedVoice = routeVoiceSuspended;
      routeVoiceSuspended = false;
      if (offWarned || resumedVoice) {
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
