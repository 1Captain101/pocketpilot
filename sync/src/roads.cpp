// Overpass "out geom" JSON -> RD01 road graph (same file format as tools/build_roads.py).
// Streaming parser + small graph caps so it fits in RAM without PSRAM.
// Detailed roads include footpaths, steps and cycleways, and every edge stores
// its road class and access flags (edge pad bits), so Walk can cut through a
// park while Drive stays on roads. Class: 1 motorway/trunk, 2 main road,
// 3 local street, 4 pedestrian street, 5 path. Bits 8/9: no entry this way
// (one-way), closed to cars.
#include "roads.h"
#include <SD.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

namespace {

// Graph caps for a full-size build, and a smaller set when free RAM is low.
struct Caps { int maxN, maxEd, maxWay, htSize; };
static const Caps CAPS_FULL = {6000, 12000, 1000, 16384};
static const Caps CAPS_SMALL = {4000, 8000, 700, 8192};

// Node: 6 bytes. lat/lon are stored as int16 offsets from base, in 2e-5 deg
// units (about 2.2 m, range about 70 km around the base).
struct __attribute__((packed)) BNode {
  int16_t la, lo;
  int16_t head;
};
// Edge: 6 bytes. toCls = node index (low 13 bits) + road class (high 3 bits).
// dflags = distance in metres (low 14 bits, max 16383) + bit14 no entry this
// direction + bit15 closed to cars.
struct __attribute__((packed)) BEdge {
  uint16_t toCls;
  int16_t next;
  uint16_t dflags;
};
struct Pt {
  float lat, lon;
  uint32_t key;  // junction bit index of this OSM node id
};

// Junction bitset: a bit is set for every OSM node that is the first or last
// node of a way. A road usually passes through such a node in the middle of
// its geometry (a footpath joins the road there), so the graph keeps those
// points too. Without this, footpaths end in mid-air and park routes fail.
// 1<<17 bits = 16 KB. A hash collision only keeps one extra point.
const uint32_t JUNC_BITS = 1u << 17;
static uint8_t juncBits[JUNC_BITS / 8];
static inline uint32_t juncIdx(double id) {
  uint64_t v = (uint64_t)id;
  uint32_t h = (uint32_t)(v ^ (v >> 25));
  return (h * 2654435761u) >> (32 - 17);
}
static inline void juncSet(uint32_t idx) { juncBits[idx >> 3] |= (uint8_t)(1u << (idx & 7)); }
static inline bool juncHas(uint32_t idx) { return (juncBits[idx >> 3] >> (idx & 7)) & 1; }

const uint16_t DF_NO_ENTRY = 0x4000;
const uint16_t DF_NO_CAR = 0x8000;
const uint16_t DF_DIST_MASK = 0x3FFF;

int roadClass(const char *hw) {
  if (!strcmp(hw, "motorway")) return 1;
  if (!strcmp(hw, "trunk") || !strcmp(hw, "primary") || !strcmp(hw, "secondary") || !strcmp(hw, "tertiary")) return 2;
  if (!strcmp(hw, "unclassified") || !strcmp(hw, "residential") || !strcmp(hw, "living_street")) return 3;
  if (!strcmp(hw, "pedestrian")) return 4;
  if (!strcmp(hw, "footway") || !strcmp(hw, "path") || !strcmp(hw, "steps") || !strcmp(hw, "cycleway") ||
      !strcmp(hw, "bridleway")) return 5;
  return 0;
}
bool loHighway(const char *h) { int c = roadClass(h); return c == 1 || c == 2; }
bool closedAccess(const char *v) { return !strcmp(v, "no") || !strcmp(v, "private"); }

struct Reader {
  File *f;
  uint8_t buf[512];
  int pos = 0, len = 0;
  bool eof = false, err = false;
  explicit Reader(File *file) : f(file) {}
  int gc() {
    if (pos >= len) {
      len = (int)f->read(buf, sizeof(buf));
      pos = 0;
      if (len <= 0) { eof = true; return -1; }
    }
    return buf[pos++];
  }
  int pk() {
    if (pos >= len) {
      len = (int)f->read(buf, sizeof(buf));
      pos = 0;
      if (len <= 0) { eof = true; return -1; }
    }
    return buf[pos];
  }
  void ws() {
    int c;
    while ((c = pk()) >= 0 && (c == ' ' || c == '\n' || c == '\r' || c == '\t')) gc();
  }
  bool expect(char ch) {
    ws();
    int c = gc();
    if (c != ch) { err = true; return false; }
    return true;
  }
};

void readStr(Reader &r, char *out, int cap) {
  r.ws();
  if (r.gc() != '"') { r.err = true; return; }
  int n = 0;
  for (;;) {
    int c = r.gc();
    if (c < 0) { r.err = true; break; }
    if (c == '"') break;
    if (c == '\\') {
      int e = r.gc();
      if (e < 0) { r.err = true; break; }
      if (e == 'u') {
        // skip 4 hex digits, store '?'
        for (int i = 0; i < 4; i++) r.gc();
        if (out && n < cap - 1) out[n++] = '?';
      } else {
        char ch = (e == 'n' || e == 't' || e == 'r') ? ' ' : (char)e;
        if (out && n < cap - 1) out[n++] = ch;
      }
    } else if (c >= 32 || c == '\t') {
      if (out && n < cap - 1) out[n++] = (char)c;
    }
  }
  if (out && cap > 0) out[n] = 0;
}

void skipVal(Reader &r) {
  r.ws();
  int c = r.pk();
  if (c < 0) { r.err = true; return; }
  if (c == '"') { readStr(r, nullptr, 0); return; }
  if (c == '{' || c == '[') {
    char open = (char)c, close = (open == '{') ? '}' : ']';
    r.gc();
    r.ws();
    if (r.pk() == close) { r.gc(); return; }
    for (;;) {
      if (open == '{') {
        readStr(r, nullptr, 0);
        r.ws();
        if (r.gc() != ':') { r.err = true; return; }
      }
      skipVal(r);
      if (r.err) return;
      r.ws();
      int d = r.gc();
      if (d == ',') continue;
      if (d == close) return;
      r.err = true;
      return;
    }
  }
  int ch;
  while ((ch = r.pk()) >= 0 && ch != ',' && ch != '}' && ch != ']' && ch != ' ' && ch != '\n' && ch != '\r' && ch != '\t') r.gc();
}

double readNum(Reader &r) {
  char b[32];
  int n = 0;
  r.ws();
  for (;;) {
    int c = r.pk();
    if (c < 0) break;
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
      r.gc();
      if (n < 31) b[n++] = (char)c;
    } else break;
  }
  b[n] = 0;
  return atof(b);
}

double distM(double lat1, double lon1, double lat2, double lon2) {
  double c = cos((lat1 + lat2) * 0.5 * 3.141592653589793 / 180.0);
  double x = (lon2 - lon1) * c * 111320.0;
  double y = (lat2 - lat1) * 111320.0;
  return sqrt(x * x + y * y);
}

double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  double c = cos((lat1 + lat2) * 0.5 * 3.141592653589793 / 180.0);
  double x = (lon2 - lon1) * c;
  double y = lat2 - lat1;
  if (x == 0.0 && y == 0.0) return 0.0;
  return atan2(x, y) * 180.0 / 3.141592653589793;
}

struct Builder {
  BNode *nodes = nullptr;
  BEdge *edges = nullptr;
  uint16_t *ht = nullptr;
  Pt *way = nullptr;
  int maxN = 0, maxEd = 0, maxWay = 0, htSize = 0;
  uint16_t nNodes = 0;
  uint16_t nEdges = 0;
  bool full = false;
  double baseLat = 0, baseLon = 0;
  bool baseSet = false;
};

void freeBuilder(Builder &b) {
  if (b.nodes) free(b.nodes);
  if (b.edges) free(b.edges);
  if (b.ht) free(b.ht);
  if (b.way) free(b.way);
  b.nodes = nullptr; b.edges = nullptr; b.ht = nullptr; b.way = nullptr;
}

bool initBuilder(Builder &b, const Caps &c) {
  memset(&b, 0, sizeof(b));
  b.maxN = c.maxN; b.maxEd = c.maxEd; b.maxWay = c.maxWay; b.htSize = c.htSize;
  // Allocate the largest block first so the heap stays unfragmented.
  b.edges = (BEdge *)malloc(sizeof(BEdge) * b.maxEd);
  b.nodes = (BNode *)malloc(sizeof(BNode) * b.maxN);
  b.ht = (uint16_t *)malloc(sizeof(uint16_t) * b.htSize);
  b.way = (Pt *)malloc(sizeof(Pt) * b.maxWay);
  if (!b.nodes || !b.edges || !b.ht || !b.way) { freeBuilder(b); return false; }
  for (int i = 0; i < b.maxWay; i++) b.way[i].key = 0xFFFFFFFFu;
  memset(b.ht, 0, sizeof(uint16_t) * b.htSize);
  for (int i = 0; i < b.maxN; i++) { b.nodes[i].head = -1; b.nodes[i].la = b.nodes[i].lo = 0; }
  b.nNodes = b.nEdges = 0;
  b.baseSet = false;
  b.full = false;
  return true;
}

int32_t qcoord(float v) { return (int32_t)lround((double)v * 100000.0); }

double nodeLat(const Builder &b, int i) { return b.baseLat + (double)b.nodes[i].la * 2e-5; }
double nodeLon(const Builder &b, int i) { return b.baseLon + (double)b.nodes[i].lo * 2e-5; }

int getNode(Builder &b, float lat, float lon) {
  if (!b.baseSet) { b.baseLat = lat; b.baseLon = lon; b.baseSet = true; }
  long dla = lround(((double)lat - b.baseLat) / 2e-5);
  long dlo = lround(((double)lon - b.baseLon) / 2e-5);
  if (dla < -32768 || dla > 32767 || dlo < -32768 || dlo > 32767) { b.full = true; return -1; }
  // Key from the stored (quantized) position, so a shared way point always
  // maps to the same node and ways connect.
  int32_t la = qcoord((float)(b.baseLat + (double)dla * 2e-5));
  int32_t lo = qcoord((float)(b.baseLon + (double)dlo * 2e-5));
  uint32_t h = ((uint32_t)la * 2654435761u ^ (uint32_t)lo * 40503u) & (uint32_t)(b.htSize - 1);
  for (int probe = 0; probe < b.htSize; probe++) {
    uint16_t v = b.ht[h];
    if (v == 0) {
      if (b.nNodes >= b.maxN) { b.full = true; return -1; }
      uint16_t idx = b.nNodes++;
      b.nodes[idx].la = (int16_t)dla;
      b.nodes[idx].lo = (int16_t)dlo;
      b.nodes[idx].head = -1;
      b.ht[h] = (uint16_t)(idx + 1);
      return idx;
    }
    uint16_t idx = (uint16_t)(v - 1);
    if (qcoord((float)nodeLat(b, idx)) == la && qcoord((float)nodeLon(b, idx)) == lo) return idx;
    h = (h + 1) & (uint32_t)(b.htSize - 1);
  }
  b.full = true;
  return -1;
}

void addDir(Builder &b, uint16_t u, uint16_t v, uint16_t d, int cls, bool noEntry, bool noCar) {
  for (int e = b.nodes[u].head; e >= 0; e = b.edges[e].next) {
    if ((b.edges[e].toCls & 0x1FFF) == v) {
      // Keep the shortest distance and the class already stored.
      if (d < (b.edges[e].dflags & DF_DIST_MASK)) {
        b.edges[e].dflags = (b.edges[e].dflags & ~DF_DIST_MASK) | (d & DF_DIST_MASK);
      }
      return;
    }
  }
  if (b.nEdges >= b.maxEd) { b.full = true; return; }
  int16_t ei = (int16_t)b.nEdges++;
  if (d > DF_DIST_MASK) d = DF_DIST_MASK;
  b.edges[ei].toCls = (uint16_t)(v | (((uint16_t)cls & 7) << 13));
  b.edges[ei].next = b.nodes[u].head;
  b.edges[ei].dflags = (uint16_t)(d | (noEntry ? DF_NO_ENTRY : 0) | (noCar ? DF_NO_CAR : 0));
  b.nodes[u].head = ei;
}

// Add a way with point simplification: keep way ends, a point every stepM,
// and bend points. This lets dense areas fit in RAM.
void addWayPts(Builder &b, int cnt, double stepM, int cls, int ow, bool carClosed) {
  if (cnt < 2) return;
  double lla = b.way[0].lat, llo = b.way[0].lon;
  double acc = 0.0;
  for (int i = 1; i < cnt; i++) {
    double lat = b.way[i].lat, lon = b.way[i].lon;
    double d = distM(lla, llo, lat, lon);
    acc += d;
    bool last = (i == cnt - 1);
    double bend = 0.0;
    if (!last) {
      double a = bearingDeg(b.way[i - 1].lat, b.way[i - 1].lon, lat, lon);
      double c = bearingDeg(lat, lon, b.way[i + 1].lat, b.way[i + 1].lon);
      bend = fabs(fmod(c - a + 540.0, 360.0) - 180.0);
    }
    if (last || acc >= stepM || (bend >= 8.0 && acc >= 5.0) ||
        (b.way[i].key != 0xFFFFFFFFu && juncHas(b.way[i].key))) {
      if (d >= 0.8 && d <= 60000.0) {
        int u = getNode(b, (float)lla, (float)llo);
        int v = getNode(b, (float)lat, (float)lon);
        if (u >= 0 && v >= 0 && u != v) {
          uint16_t dm = (uint16_t)(d < 1 ? 1 : (d > 65000 ? 65000 : d));
          bool fwdNo = (ow == -1);  // one-way against this direction
          bool revNo = (ow == 1);
          addDir(b, (uint16_t)u, (uint16_t)v, dm, cls, fwdNo, carClosed);
          addDir(b, (uint16_t)v, (uint16_t)u, dm, cls, revNo, carClosed);
        }
      }
      lla = lat; llo = lon; acc = 0.0;
      if (b.full) return;
    }
  }
}

void parseTags(Reader &r, char *hw, int cap, int &ow, bool &carClosed) {
  char accBuf[24];
  int accPrio = 0;
  accBuf[0] = 0;
  ow = 0;
  if (!r.expect('{')) return;
  r.ws();
  if (r.pk() == '}') { r.gc(); return; }
  for (;;) {
    char k[32], v[24];
    readStr(r, k, sizeof(k));
    if (r.err) return;
    r.ws();
    if (r.gc() != ':') { r.err = true; return; }
    r.ws();
    v[0] = 0;
    if (!strcmp(k, "highway")) readStr(r, hw, cap);
    else if (!strcmp(k, "oneway") || !strcmp(k, "junction") || !strcmp(k, "motorcar") ||
             !strcmp(k, "motor_vehicle") || !strcmp(k, "vehicle") || !strcmp(k, "access")) {
      readStr(r, v, sizeof(v));
      if (!strcmp(k, "oneway")) {
        if (!strcmp(v, "yes") || !strcmp(v, "true") || !strcmp(v, "1")) ow = 1;
        else if (!strcmp(v, "-1") || !strcmp(v, "reverse")) ow = -1;
      } else if (!strcmp(k, "junction")) {
        if (!strcmp(v, "roundabout") || !strcmp(v, "circular")) ow = 1;
      } else {
        // Car access: motorcar > motor_vehicle > vehicle > access.
        int prio = !strcmp(k, "motorcar") ? 4 : (!strcmp(k, "motor_vehicle") ? 3 : (!strcmp(k, "vehicle") ? 2 : 1));
        if (prio > accPrio) {
          accPrio = prio;
          strncpy(accBuf, v, sizeof(accBuf) - 1);
          accBuf[sizeof(accBuf) - 1] = 0;
        }
      }
    } else skipVal(r);
    if (r.err) return;
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == '}') break;
    r.err = true;
    return;
  }
  carClosed = accPrio > 0 && closedAccess(accBuf);
}

void parseNodeIds(Reader &r, Builder &b, int &cnt) {
  cnt = 0;
  if (!r.expect('[')) return;
  r.ws();
  if (r.pk() == ']') { r.gc(); return; }
  for (;;) {
    double id = readNum(r);
    if (r.err) return;
    if (cnt < b.maxWay) {
      b.way[cnt].key = juncIdx(id);
      cnt++;
    }
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == ']') return;
    r.err = true;
    return;
  }
}

void parseGeometry(Reader &r, Builder &b, int &cnt) {
  cnt = 0;
  if (!r.expect('[')) return;
  r.ws();
  if (r.pk() == ']') { r.gc(); return; }
  for (;;) {
    if (!r.expect('{')) return;
    double lat = 0, lon = 0;
    r.ws();
    if (r.pk() == '}') { r.gc(); }
    else {
      for (;;) {
        char k[24];
        readStr(r, k, sizeof(k));
        if (r.err) return;
        r.ws();
        if (r.gc() != ':') { r.err = true; return; }
        r.ws();
        if (!strcmp(k, "lat")) lat = readNum(r);
        else if (!strcmp(k, "lon")) lon = readNum(r);
        else skipVal(r);
        if (r.err) return;
        r.ws();
        int d = r.gc();
        if (d == ',') { r.ws(); continue; }
        if (d == '}') break;
        r.err = true;
        return;
      }
    }
    if (cnt < b.maxWay) {
      b.way[cnt].lat = (float)lat;
      b.way[cnt].lon = (float)lon;
      cnt++;
    }
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == ']') return;
    r.err = true;
    return;
  }
}

void parseElement(Reader &r, Builder &b, bool loOnly, int pass, double stepM) {
  if (!r.expect('{')) return;
  char hw[24] = "";
  int idCnt = 0, geoCnt = 0, ow = 0;
  bool carClosed = false;
  r.ws();
  if (r.pk() == '}') { r.gc(); return; }
  for (;;) {
    char k[24];
    readStr(r, k, sizeof(k));
    if (r.err) return;
    r.ws();
    if (r.gc() != ':') { r.err = true; return; }
    r.ws();
    if (!strcmp(k, "tags")) parseTags(r, hw, sizeof(hw), ow, carClosed);
    else if (!strcmp(k, "geometry")) parseGeometry(r, b, geoCnt);
    else if (!strcmp(k, "nodes")) parseNodeIds(r, b, idCnt);
    else skipVal(r);
    if (r.err) return;
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == '}') break;
    r.err = true;
    return;
  }
  int ptCnt = geoCnt < idCnt ? geoCnt : idCnt;
  if (!hw[0] || ptCnt < 2) return;
  int cls = roadClass(hw);
  bool use = loOnly ? (cls == 1 || cls == 2) : (cls >= 1 && cls <= 5);
  if (!use) return;
  if (pass < 0) {
    // Collect pass: mark first and last OSM node of every way as a junction.
    juncSet(b.way[0].key);
    juncSet(b.way[ptCnt - 1].key);
    return;
  }
  if (loOnly) {
    if (cls != 1 && cls != 2) return;
  } else if (pass == 0) {
    // Pass 0: streets first, so a dense area still gets a complete street
    // graph even when the path set does not fit.
    if (cls == 5) return;
  } else {
    if (cls != 5) return;
  }
  addWayPts(b, ptCnt, stepM, cls, ow, carClosed);
  if (b.full) r.err = true;  // stop: graph is full
}

bool buildGraphPass(const char *jsonPath, bool loOnly, Builder &b, double stepM, int pass) {
  File jf = SD.open(jsonPath, FILE_READ);
  if (!jf) return false;
  Reader r(&jf);
  if (r.expect('{')) {
    r.ws();
    while (!r.err && r.pk() != '}') {
      char k[24];
      readStr(r, k, sizeof(k));
      if (r.err) break;
      r.ws();
      if (r.gc() != ':') break;
      r.ws();
      if (!strcmp(k, "elements") && r.pk() == '[') {
        r.gc();
        r.ws();
        if (r.pk() == ']') { r.gc(); break; }
        for (;;) {
          parseElement(r, b, loOnly, pass, stepM);
          if (r.err) break;
          r.ws();
          int d = r.gc();
          if (d == ',') { r.ws(); continue; }
          if (d == ']') break;
          break;
        }
        break;
      } else {
        skipVal(r);
        r.ws();
        int d = r.gc();
        if (d == ',') { r.ws(); continue; }
        break;
      }
    }
  }
  jf.close();
  return b.nNodes > 1 && b.nEdges > 1;
}

bool writeRoadFile(const char *outPath, Builder &b) {
  SD.remove(outPath);
  File f = SD.open(outPath, FILE_WRITE);
  if (!f) return false;
  uint8_t hdr[12] = {'R', 'D', '0', '1', 0, 0, 0, 0, 0, 0, 0, 0};
  uint32_t nn = b.nNodes, ne = b.nEdges;
  memcpy(hdr + 4, &nn, 4);
  memcpy(hdr + 8, &ne, 4);
  bool writeOk = f.write(hdr, 12) == 12;
  uint32_t off = 0;
  for (uint32_t i = 0; i < nn; i++) {
    uint8_t rec[16];
    float la = (float)nodeLat(b, (int)i), lo = (float)nodeLon(b, (int)i);
    uint16_t cnt = 0;
    for (int e = b.nodes[i].head; e >= 0; e = b.edges[e].next) cnt++;
    uint16_t pad = 0;
    memcpy(rec, &la, 4);
    memcpy(rec + 4, &lo, 4);
    memcpy(rec + 8, &off, 4);
    memcpy(rec + 12, &cnt, 2);
    memcpy(rec + 14, &pad, 2);
    if (f.write(rec, 16) != 16) writeOk = false;
    off += cnt;
  }
  for (uint32_t i = 0; i < nn; i++) {
    for (int e = b.nodes[i].head; e >= 0; e = b.edges[e].next) {
      uint8_t rec[8];
      uint32_t to = b.edges[e].toCls & 0x1FFF;
      uint16_t dm = b.edges[e].dflags & DF_DIST_MASK;
      uint16_t pad = (uint16_t)((b.edges[e].toCls >> 13) & 7);
      if (b.edges[e].dflags & DF_NO_ENTRY) pad |= 0x100;  // one-way, wrong way
      if (b.edges[e].dflags & DF_NO_CAR) pad |= 0x200;    // closed to cars
      memcpy(rec, &to, 4);
      memcpy(rec + 4, &dm, 2);
      memcpy(rec + 6, &pad, 2);
      if (f.write(rec, 8) != 8) writeOk = false;
    }
  }
  f.close();
  if (!writeOk) SD.remove(outPath);
  return writeOk;
}

}  // namespace

bool buildRoadFileFromOverpass(const char *jsonPath, bool loOnly, const char *outPath, uint32_t &outNodes,
                               uint32_t &outEdges, double stepM) {
  outNodes = outEdges = 0;
  Builder b;
  if (!initBuilder(b, CAPS_FULL) && !initBuilder(b, CAPS_SMALL)) { freeBuilder(b); return false; }
  if (stepM <= 0.0) stepM = loOnly ? 100.0 : 35.0;
  memset(juncBits, 0, sizeof(juncBits));
  buildGraphPass(jsonPath, loOnly, b, stepM, -1);
  buildGraphPass(jsonPath, loOnly, b, stepM, 0);
  if (!loOnly && !b.full && b.nNodes > 1) {
    // Pass 1: add footpaths and other paths into the space that is left.
    buildGraphPass(jsonPath, loOnly, b, stepM, 1);
  }
  bool ok = b.nNodes > 1 && b.nEdges > 1;
  if (ok) ok = writeRoadFile(outPath, b);
  outNodes = b.nNodes;
  outEdges = b.nEdges;
  freeBuilder(b);
  return ok;
}
