#include "search.h"
#include <math.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <stdio.h>


#ifdef HOST_TEST
#include <stdio.h>
#include <dirent.h>
#include <strings.h>
struct FH {
  FILE *f = nullptr;
  bool open(const char *p) { f = fopen(p, "rb"); return f != nullptr; }
  bool seek(uint32_t pos) { return fseek(f, pos, SEEK_SET) == 0; }
  int read(void *b, int n) { return (int)fread(b, 1, n, f); }
  uint32_t size() { long at = ftell(f); if (at < 0 || fseek(f, 0, SEEK_END) != 0) return 0; long end = ftell(f); fseek(f, at, SEEK_SET); return end < 0 ? 0 : (uint32_t)end; }
  void close() { if (f) { fclose(f); f = nullptr; } }
  operator bool() const { return f != nullptr; }
};
static const char *IDX_PATH = "map/places.idx";
static const char *DAT_PATH = "map/places.dat";
static const char *GEO_PATH = "map/places.geo";
static const char *EXTRA_DIR = "map/places";
static void yieldPoll() {}
#else
#include <SD.h>
#include "gnss.h"
struct FH {
  File f;
  bool open(const char *p) { f = SD.open(p, FILE_READ); return (bool)f; }
  bool seek(uint32_t pos) { return f.seek(pos); }
  int read(void *b, int n) { return f.read((uint8_t *)b, n); }
  uint32_t size() { return (uint32_t)f.size(); }
  void close() { if (f) f.close(); }
  operator bool() { return (bool)f; }
};
static const char *IDX_PATH = "/map/places.idx";
static const char *DAT_PATH = "/map/places.dat";
static const char *GEO_PATH = "/map/places.geo";
static const char *EXTRA_DIR = "/map/places";
// Check the GPS often, but sleep only once every 8 calls (fewer 1 ms gaps).
static void yieldPoll() {
  gnss.poll();
  static uint8_t n = 0;
  if ((++n & 7) == 0) delay(1);
}
#endif

PlaceSearch placeSearch;

static const int KEY_LEN = 22;
static const int ENT = 36;  // key[22] + off u32 + rank u16 + lat f32 + lon f32
static const int HDR = 8;
static const int MAX_DB = 5;

struct DB {
  FH idx, dat;
  uint32_t count = 0;
  bool open(const char *ip, const char *dp) {
    if (!idx.open(ip)) return false;
    if (!dat.open(dp)) { idx.close(); return false; }
    uint8_t h[8];
    if (idx.read(h, 8) != 8 || memcmp(h, "PIX1", 4)) { idx.close(); dat.close(); return false; }
    memcpy(&count, h + 4, 4);
    // Reject truncated or corrupt indexes before trusting their count. Every
    // record is fixed width, so this also keeps later offset arithmetic sane.
    if (count == 0 || (uint64_t)HDR + (uint64_t)count * ENT > idx.size()) {
      idx.close(); dat.close(); return false;
    }
    return true;
  }
  void close() { idx.close(); dat.close(); }
};
static DB dbs[MAX_DB];
static int dbCount = 0;
static int mainDbCount = 0;  // 1 if /map/places.dat is open, else 0; extras start here

static void addExtraDbs() {
#ifdef HOST_TEST
  DIR *dir = opendir(EXTRA_DIR);
  if (!dir) return;
  struct dirent *de;
  while (dbCount < MAX_DB && (de = readdir(dir))) {
    const char *nm = de->d_name;
    size_t l = strlen(nm);
    if (l > 4 && !strcasecmp(nm + l - 4, ".idx")) {
      char ip[128], dp[128];
      snprintf(ip, sizeof(ip), "%s/%s", EXTRA_DIR, nm);
      snprintf(dp, sizeof(dp), "%s/%.*s.dat", EXTRA_DIR, (int)(l - 4), nm);
      if (dbs[dbCount].open(ip, dp)) dbCount++;
    }
  }
  closedir(dir);
#else
  File dir = SD.open(EXTRA_DIR);
  if (!dir) return;
  if (!dir.isDirectory()) { dir.close(); return; }
  while (dbCount < MAX_DB) {
    File e = dir.openNextFile();
    if (!e) break;
    if (!e.isDirectory()) {
      const char *nm = e.name();
      const char *base = strrchr(nm, '/');
      if (base) nm = base + 1;
      size_t l = strlen(nm);
      if (l > 4 && l < 40 && !strcasecmp(nm + l - 4, ".idx")) {
        char ip[64], dp[64];
        snprintf(ip, sizeof(ip), "%s/%s", EXTRA_DIR, nm);
        snprintf(dp, sizeof(dp), "%s/%.*s.dat", EXTRA_DIR, (int)(l - 4), nm);
        if (dbs[dbCount].open(ip, dp)) dbCount++;
      }
    }
    e.close();
  }
  dir.close();
#endif
}

bool PlaceSearch::begin() {
  ready = false;
  for (int i = 0; i < dbCount; i++) dbs[i].close();
  dbCount = 0;
  mainDbCount = 0;
  idxCount = 0;
  if (dbs[0].open(IDX_PATH, DAT_PATH)) {
    idxCount += dbs[0].count;
    dbCount = 1;
    mainDbCount = 1;
  }
  addExtraDbs();
  for (int i = mainDbCount; i < dbCount; i++) idxCount += dbs[i].count;
  ready = dbCount > 0;
  return ready;
}

static double distKm(double a, double b, double c, double d) {
  const double r = M_PI / 180;
  double s1 = sin((c - a) * r / 2), s2 = sin((d - b) * r / 2);
  double h = s1 * s1 + cos(a * r) * cos(c * r) * s2 * s2;
  return 2 * 6371.0 * asin(sqrt(h > 1 ? 1 : h));
}


static void normalize(const char *in, char *out, int n) {
  int j = 0;
  bool sp = true;
  for (int i = 0; in[i] && j < n - 1; i++) {
    char c = tolower((unsigned char)in[i]);
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) { out[j++] = c; sp = false; }
    else if (!sp) { out[j++] = ' '; sp = true; }
  }
  while (j > 0 && out[j - 1] == ' ') j--;
  out[j] = 0;
}

static bool readKey(DB &db, uint32_t i, char *k) {
  if (!db.idx.seek(HDR + i * ENT)) return false;
  return db.idx.read(k, KEY_LEN) == KEY_LEN;
}


static uint32_t lowerBound(DB &db, const char *prefix, int plen, uint32_t n) {
  uint32_t lo = 0, hi = n;
  char k[KEY_LEN];
  char p[KEY_LEN];
  memset(p, 0, KEY_LEN);
  memcpy(p, prefix, plen);
  while (lo < hi) {
    uint32_t mid = (lo + hi) / 2;
    if (!readKey(db, mid, k)) return n;  // Treat an unreadable index as no match.
    if (memcmp(k, p, KEY_LEN) < 0) lo = mid + 1; else hi = mid;
  }
  return lo;
}

struct Cand { uint32_t off; uint8_t db; float score; float dist; };

static bool readRec(DB &db, uint32_t off, PlaceRec &r, char *srch, int srchN) {
  uint8_t h[15];
  if (!db.dat.seek(off) || db.dat.read(h, 15) != 15) return false;
  memcpy(&r.lat, h, 4);
  memcpy(&r.lon, h + 4, 4);
  memcpy(&r.rank, h + 8, 2);
  r.zoom = h[10];
  int le = h[11], lz = h[12], ld = h[13], ls = h[14];
  auto rd = [&](char *dst, int len, int cap) {
    int n = len < cap - 1 ? len : cap - 1;
    if (n > 0 && db.dat.read(dst, n) != n) return false;
    dst[n] = 0;
    if (len > n) { char tmp[64]; int rest = len - n; while (rest > 0) { int c = rest > 64 ? 64 : rest; if (db.dat.read(tmp, c) != c) return false; rest -= c; } }
    return true;
  };
  if (!rd(r.en, le, sizeof(r.en)) || !rd(r.zh, lz, sizeof(r.zh)) ||
      !rd(r.det, ld, sizeof(r.det)) || !rd(srch, ls, srchN)) return false;
  return true;
}

int PlaceSearch::search(const char *q, bool hasPos, double lat, double lon, PlaceRec *out, int maxOut) {
  if (!ready) return 0;
  char nq[64];
  normalize(q, nq, sizeof(nq));
  if (!nq[0]) return 0;


  char *words[6];
  int nw = 0;
  char buf[64];
  strcpy(buf, nq);
  for (char *t = strtok(buf, " "); t && nw < 6; t = strtok(nullptr, " ")) words[nw++] = t;
  int best = 0;
  for (int i = 1; i < nw; i++) if (strlen(words[i]) > strlen(words[best])) best = i;
  const char *key = words[best];
  int plen = strlen(key);
  if (plen > KEY_LEN) plen = KEY_LEN;


  const int MAXC = 48;
  Cand cand[MAXC];
  int nc = 0;
  const int SCAN = 20000;
  uint8_t blk[ENT * 32];

  for (int pass = 0; pass < 2; pass++) {
    if (pass == 0 && nw < 2) continue;
    char joined[64];
    const char *pk = key;
    int pl = plen;
    if (pass == 0) {
      int j = 0;
      for (int i = 0; i < nw; i++) for (const char *c = words[i]; *c && j < 63; c++) joined[j++] = *c;
      joined[j] = 0;
      pk = joined;
      pl = j > KEY_LEN ? KEY_LEN : j;
    }
    for (int di = 0; di < dbCount; di++) {
      DB &db = dbs[di];
      int poolStart = nc;
      uint32_t i = lowerBound(db, pk, pl, db.count);
      int scanned = 0;
      bool done = false;
      while (!done && i < db.count && scanned < SCAN) {
        int n = (int)((db.count - i) < 32 ? (db.count - i) : 32);
        if (!db.idx.seek(HDR + i * ENT) || db.idx.read(blk, n * ENT) != n * ENT) break;
        for (int e = 0; e < n; e++) {
          const uint8_t *p = blk + e * ENT;
          if (memcmp(p, pk, pl) != 0) { done = true; break; }
          uint32_t off; uint16_t rank; float la, lo;
          memcpy(&off, p + 22, 4); memcpy(&rank, p + 26, 2); memcpy(&la, p + 28, 4); memcpy(&lo, p + 32, 4);
          bool exact = (pl < KEY_LEN) ? (p[pl] == 0) : true;
          float d = hasPos ? (float)distKm(lat, lon, la, lo) : -1;
          float sc = rank + (exact ? 60 : 0) + (pass == 0 ? 100 : 0) - (hasPos ? 70.0f * log10f(1 + d) : 0);
          bool dup = false;
          for (int c = 0; c < nc; c++) {
            if (cand[c].off == off && cand[c].db == (uint8_t)di) {
              if (sc > cand[c].score) cand[c].score = sc;
              dup = true;
              break;
            }
          }
          if (!dup) {
            int cap = pass == 0 ? MAXC / 2 : MAXC;
            if (nc < cap) cand[nc++] = {off, (uint8_t)di, sc, d};
            else if (nc > poolStart) {
              int mi = poolStart;
              for (int c = poolStart + 1; c < nc; c++) if (cand[c].score < cand[mi].score) mi = c;
              if (sc > cand[mi].score) cand[mi] = {off, (uint8_t)di, sc, d};
            }
          }
        }
        i += n;
        scanned += n;
        if ((scanned & 255) == 0) yieldPoll();
      }
    }
  }


  for (int a = 1; a < nc; a++) {
    Cand t = cand[a];
    int b = a - 1;
    while (b >= 0 && cand[b].score < t.score) { cand[b + 1] = cand[b]; b--; }
    cand[b + 1] = t;
  }

  char phrase[72];
  snprintf(phrase, sizeof(phrase), " %s", nq);
  int no = 0;
  char srch[176];
  for (int c = 0; c < nc && no < maxOut; c++) {
    PlaceRec r;
    if (!readRec(dbs[cand[c].db], cand[c].off, r, srch, sizeof(srch))) continue;
    bool okAll = true;
    for (int w = 0; w < nw; w++) if (!strstr(srch, words[w])) { okAll = false; break; }
    if (!okAll) continue;
    r.distKm = cand[c].dist;
    r.score = cand[c].score;

    if (nw > 1) {
      char hay[180];
      snprintf(hay, sizeof(hay), " %s ", srch);
      for (const char *p = strstr(hay, phrase); p; p = strstr(p + 1, phrase)) {
        char after = p[strlen(phrase)];
        if (after == ' ' || after == 0) { r.score += 150; break; }
      }
    }
    out[no++] = r;
    if ((c & 7) == 0) yieldPoll();
  }

  for (int a = 1; a < no; a++) {
    PlaceRec t = out[a];
    int b = a - 1;
    while (b >= 0 && out[b].score < t.score) { out[b + 1] = out[b]; b--; }
    out[b + 1] = t;
  }
  return no;
}

// Nearest places from /map/places.geo: 20-byte records sorted by 0.1 degree
// cell: {u32 cell, u32 dat offset, f32 lat, f32 lon, u8 db, u8 pad[3]}.
static inline uint32_t geoCell(double lat, double lon) {
  int ilat = (int)floor((lat + 90.0) * 10.0);
  int ilon = (int)floor((lon + 180.0) * 10.0);
  if (ilat < 0) ilat = 0; if (ilat > 1799) ilat = 1799;
  if (ilon < 0) ilon = 0; if (ilon > 3599) ilon = 3599;
  return (uint32_t)ilat * 3600u + (uint32_t)ilon;
}

int PlaceSearch::nearby(double lat, double lon, PlaceRec *out, int maxOut) {
  if (!ready || maxOut <= 0) return 0;
  struct Cand { uint32_t off; uint8_t db; float dist; };
  const int KEEP = 64;
  Cand best[KEEP];
  int nb = 0;
  // 1. Global places.geo: fast nearby lookup for the big /map/places.dat.
  FH geo;
  if (geo.open(GEO_PATH)) {
    uint8_t h[8];
    if (geo.read(h, 8) == 8 && (memcmp(h, "GEO1", 4) == 0 || memcmp(h, "GEO2", 4) == 0)) {
      bool geo2 = memcmp(h, "GEO2", 4) == 0;
      uint32_t cnt;
      memcpy(&cnt, h + 4, 4);
      int clat = (int)floor((lat + 90.0) * 10.0);
      int clon = (int)floor((lon + 180.0) * 10.0);
      uint8_t blk[20 * 32];
      // One binary search per degree row instead of one per cell. The three
      // wanted cells in a row sit next to each other in the file.
      int r0 = clat - 1 < 0 ? 0 : clat - 1;
      int r1 = clat + 1 > 1799 ? 1799 : clat + 1;
      int cLo = clon - 1 < 0 ? 0 : clon - 1;
      int cHi = clon + 1 > 3599 ? 3599 : clon + 1;
      uint32_t rowLo = 0, rowHi = cnt;
      for (int ilat = r0; ilat <= r1; ilat++) {
        {
          uint32_t want = (uint32_t)ilat * 3600u + (uint32_t)cLo;
          uint32_t wantEnd = (uint32_t)ilat * 3600u + (uint32_t)cHi;
          // GEO2 has a row directory after the records: 1801 u32 starts.
          // One 8-byte read gives the whole degree row, so each row lookup
          // is a short binary search inside that row only.
          if (geo2) {
            uint32_t rs[2];
            if (geo.seek(8 + cnt * 20 + (uint32_t)ilat * 4) && geo.read(rs, 8) == 8) {
              rowLo = rs[0] < cnt ? rs[0] : cnt;
              rowHi = rs[1] < cnt ? rs[1] : cnt;
              if (rowHi < rowLo) rowHi = rowLo;
            } else { rowLo = 0; rowHi = cnt; }
          }
          uint32_t lo = rowLo, hi = rowHi;
          while (lo < hi) {
            uint32_t mid = (lo + hi) / 2;
            uint8_t b[20];
            if (!geo.seek(8 + mid * 20) || geo.read(b, 20) != 20) { hi = lo; break; }
            uint32_t c; memcpy(&c, b, 4);
            if (c < want) lo = mid + 1; else hi = mid;
          }
          uint32_t i = lo;
          bool done = false;
          while (i < rowHi && !done) {
            uint32_t n = (rowHi - i) < 32 ? (rowHi - i) : 32;
            if (!geo.seek(8 + i * 20) || geo.read(blk, (int)(n * 20)) != (int)(n * 20)) break;
            for (uint32_t e = 0; e < n; e++) {
              const uint8_t *p = blk + e * 20;
              uint32_t c; memcpy(&c, p, 4);
              if (c > wantEnd) { done = true; break; }
              uint32_t off; float pla, plo;
              memcpy(&off, p + 4, 4); memcpy(&pla, p + 8, 4); memcpy(&plo, p + 12, 4);
              if (pla < -90 || pla > 90 || plo < -180 || plo > 180) continue;
              float d = (float)distKm(lat, lon, pla, plo);
              uint8_t db = p[16];
              if (db >= (uint8_t)dbCount) db = 0;
              bool dup = false;
              for (int k = 0; k < nb; k++) {
                if (best[k].off == off && best[k].db == db) {
                  if (d < best[k].dist) best[k].dist = d;
                  dup = true; break;
                }
              }
              if (dup) continue;
              if (nb < KEEP) best[nb++] = {off, db, d};
              else {
                int wi = 0;
                for (int k = 1; k < nb; k++) if (best[k].dist > best[wi].dist) wi = k;
                if (d < best[wi].dist) best[wi] = {off, db, d};
              }
            }
            i += n;
          }
        }
      }
    }
    geo.close();
  }
  // 2. Area databases from O-NAV Sync: they are small (up to 3000 keys), so
  // scan their index positions. Downloaded places then show in Near me even
  // when they are not in the global places.geo file.
  const int EXTRA_BLK = 16;
  for (int di = mainDbCount; di < dbCount; di++) {
    DB &db = dbs[di];
    uint8_t blk[ENT * EXTRA_BLK];
    for (uint32_t i = 0; i < db.count; i += EXTRA_BLK) {
      uint32_t n = (db.count - i) < EXTRA_BLK ? (db.count - i) : EXTRA_BLK;
      if (!db.idx.seek(HDR + i * ENT) || db.idx.read(blk, (int)(n * ENT)) != (int)(n * ENT)) break;
      for (uint32_t e = 0; e < n; e++) {
        const uint8_t *p = blk + e * ENT;
        uint32_t off; float pla, plo;
        memcpy(&off, p + 22, 4); memcpy(&pla, p + 28, 4); memcpy(&plo, p + 32, 4);
        if (pla < -90 || pla > 90 || plo < -180 || plo > 180) continue;
        float d = (float)distKm(lat, lon, pla, plo);
        if (d > 25.0f) continue;
        bool dup = false;
        for (int k = 0; k < nb; k++) {
          if (best[k].off == off && best[k].db == (uint8_t)di) {
            if (d < best[k].dist) best[k].dist = d;
            dup = true; break;
          }
        }
        if (dup) continue;
        if (nb < KEEP) best[nb++] = {off, (uint8_t)di, d};
        else {
          int wi = 0;
          for (int k = 1; k < nb; k++) if (best[k].dist > best[wi].dist) wi = k;
          if (d < best[wi].dist) best[wi] = {off, (uint8_t)di, d};
        }
      }
      if ((i & 255) == 0) yieldPoll();
    }
  }
  if (nb == 0) return 0;
  for (int a = 1; a < nb; a++) {
    Cand t = best[a]; int b = a - 1;
    while (b >= 0 && best[b].dist > t.dist) { best[b + 1] = best[b]; b--; }
    best[b + 1] = t;
  }
  char srch[176];
  int no = 0;
  for (int k = 0; k < nb && no < maxOut; k++) {
    PlaceRec r;
    if (!readRec(dbs[best[k].db], best[k].off, r, srch, sizeof(srch))) continue;
    // The same place often has several records (shop, building, amenity) at
    // the same spot. Keep one row per name and prefer the higher rank.
    int dup = -1;
    for (int o = 0; o < no; o++) {
      if (out[o].en[0] && strcasecmp(out[o].en, r.en) == 0 &&
          distKm(out[o].lat, out[o].lon, r.lat, r.lon) < 0.12) { dup = o; break; }
    }
    r.distKm = best[k].dist;
    r.score = 0;
    if (dup >= 0) {
      if (r.rank > out[dup].rank) out[dup] = r;
      continue;
    }
    out[no++] = r;
    if ((k & 7) == 0) yieldPoll();
  }
  // A replaced duplicate can change the distance order slightly; keep the
  // list sorted from nearest to farthest.
  for (int a = 1; a < no; a++) {
    PlaceRec t = out[a];
    int b = a - 1;
    while (b >= 0 && out[b].distKm > t.distKm) { out[b + 1] = out[b]; b--; }
    out[b + 1] = t;
  }
  return no;
}
