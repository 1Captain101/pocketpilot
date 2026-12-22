// Overpass "out geom" JSON -> RD01 road graph (same format as tools/build_roads.py).
// Streaming parser + small graph caps so it fits in RAM without PSRAM.
#include "roads.h"
#include <SD.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

namespace {

const int MAX_N = 6000;
const int MAX_ED = 15000;  // directed edges (about 7500 undirected)
const int MAX_WAY_PTS = 1200;
const int HT_SIZE = 16384;  // power of two

struct __attribute__((packed)) BNode {
  float lat, lon;
  int16_t head;
  uint16_t cnt;
};
struct __attribute__((packed)) BEdge {
  uint16_t to;
  int16_t next;
  uint16_t dist;
};
struct Pt {
  float lat, lon;
};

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

bool loHighway(const char *h) {
  return !strcmp(h, "motorway") || !strcmp(h, "trunk") || !strcmp(h, "primary") || !strcmp(h, "secondary");
}

struct Builder {
  BNode *nodes = nullptr;
  BEdge *edges = nullptr;
  uint16_t *ht = nullptr;
  uint16_t nNodes = 0;
  uint16_t nEdges = 0;
  bool full = false;
  Pt *way = nullptr;
};

void freeBuilder(Builder &b) {
  if (b.nodes) free(b.nodes);
  if (b.edges) free(b.edges);
  if (b.ht) free(b.ht);
  if (b.way) free(b.way);
  b.nodes = nullptr; b.edges = nullptr; b.ht = nullptr; b.way = nullptr;
}

bool initBuilder(Builder &b) {
  b.nodes = (BNode *)malloc(sizeof(BNode) * MAX_N);
  b.edges = (BEdge *)malloc(sizeof(BEdge) * MAX_ED);
  b.ht = (uint16_t *)malloc(sizeof(uint16_t) * HT_SIZE);
  b.way = (Pt *)malloc(sizeof(Pt) * MAX_WAY_PTS);
  if (!b.nodes || !b.edges || !b.ht || !b.way) { freeBuilder(b); return false; }
  memset(b.ht, 0, sizeof(uint16_t) * HT_SIZE);
  for (int i = 0; i < MAX_N; i++) { b.nodes[i].head = -1; b.nodes[i].cnt = 0; b.nodes[i].lat = b.nodes[i].lon = 0; }
  b.nNodes = b.nEdges = 0;
  return true;
}

int32_t qcoord(float v) { return (int32_t)lround((double)v * 100000.0); }

int getNode(Builder &b, float lat, float lon) {
  int32_t la = qcoord(lat), lo = qcoord(lon);
  uint32_t h = ((uint32_t)la * 2654435761u ^ (uint32_t)lo * 40503u) & (HT_SIZE - 1);
  for (int probe = 0; probe < HT_SIZE; probe++) {
    uint16_t v = b.ht[h];
    if (v == 0) {
      if (b.nNodes >= MAX_N) { b.full = true; return -1; }
      uint16_t idx = b.nNodes++;
      b.nodes[idx].lat = lat;
      b.nodes[idx].lon = lon;
      b.nodes[idx].head = -1;
      b.nodes[idx].cnt = 0;
      b.ht[h] = (uint16_t)(idx + 1);
      return idx;
    }
    uint16_t idx = (uint16_t)(v - 1);
    if (qcoord(b.nodes[idx].lat) == la && qcoord(b.nodes[idx].lon) == lo) return idx;
    h = (h + 1) & (HT_SIZE - 1);
  }
  b.full = true;
  return -1;
}

void addDir(Builder &b, uint16_t u, uint16_t v, uint16_t d) {
  for (int e = b.nodes[u].head; e >= 0; e = b.edges[e].next) {
    if (b.edges[e].to == v) {
      if (d < b.edges[e].dist) b.edges[e].dist = d;
      return;
    }
  }
  if (b.nEdges >= MAX_ED) { b.full = true; return; }
  int16_t ei = (int16_t)b.nEdges++;
  b.edges[ei].to = v;
  b.edges[ei].next = b.nodes[u].head;
  b.edges[ei].dist = d;
  b.nodes[u].head = ei;
  b.nodes[u].cnt++;
}

void addWay(Builder &b) {
  for (int i = 1; i < (int)MAX_WAY_PTS; i++) {
    // way points are stored in b.way; length in extra global below
  }
}

// Add a way with point simplification: keep way ends, a point every stepM,
// and bend points. This lets large main-road areas fit in RAM.
void addWayPts(Builder &b, int cnt, double stepM) {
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
    if (last || acc >= stepM || (bend >= 8.0 && acc >= 5.0)) {
      if (d >= 0.8 && d <= 60000.0) {
        int u = getNode(b, (float)lla, (float)llo);
        int v = getNode(b, (float)lat, (float)lon);
        if (u >= 0 && v >= 0 && u != v) {
          uint16_t dm = (uint16_t)(d < 1 ? 1 : (d > 65000 ? 65000 : d));
          addDir(b, (uint16_t)u, (uint16_t)v, dm);
          addDir(b, (uint16_t)v, (uint16_t)u, dm);
        }
      }
      lla = lat; llo = lon; acc = 0.0;
      if (b.full) return;
    }
  }
}

void parseTags(Reader &r, char *hw, int cap) {
  if (!r.expect('{')) return;
  r.ws();
  if (r.pk() == '}') { r.gc(); return; }
  for (;;) {
    char k[32];
    readStr(r, k, sizeof(k));
    if (r.err) return;
    r.ws();
    if (r.gc() != ':') { r.err = true; return; }
    r.ws();
    if (!strcmp(k, "highway")) readStr(r, hw, cap);
    else skipVal(r);
    if (r.err) return;
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == '}') return;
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
    if (cnt < MAX_WAY_PTS) {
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

void parseElement(Reader &r, Builder &b, bool loOnly, double stepM) {
  if (!r.expect('{')) return;
  char hw[24] = "";
  int ptCnt = 0;
  r.ws();
  if (r.pk() == '}') { r.gc(); return; }
  for (;;) {
    char k[24];
    readStr(r, k, sizeof(k));
    if (r.err) return;
    r.ws();
    if (r.gc() != ':') { r.err = true; return; }
    r.ws();
    if (!strcmp(k, "tags")) parseTags(r, hw, sizeof(hw));
    else if (!strcmp(k, "geometry")) parseGeometry(r, b, ptCnt);
    else skipVal(r);
    if (r.err) return;
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == '}') break;
    r.err = true;
    return;
  }
  if (hw[0] && ptCnt >= 2 && (!loOnly || loHighway(hw))) {
    addWayPts(b, ptCnt, stepM);
    if (b.full) r.err = true;  // stop: graph is full
  }
}

bool buildGraph(const char *jsonPath, bool loOnly, Builder &b, double stepM) {
  File jf = SD.open(jsonPath, FILE_READ);
  if (!jf) return false;
  if (!initBuilder(b)) { jf.close(); return false; }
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
          parseElement(r, b, loOnly, stepM);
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
  f.write(hdr, 12);
  uint32_t off = 0;
  for (uint32_t i = 0; i < nn; i++) {
    uint8_t rec[16];
    float la = b.nodes[i].lat, lo = b.nodes[i].lon;
    uint16_t cnt = b.nodes[i].cnt, pad = 0;
    memcpy(rec, &la, 4);
    memcpy(rec + 4, &lo, 4);
    memcpy(rec + 8, &off, 4);
    memcpy(rec + 12, &cnt, 2);
    memcpy(rec + 14, &pad, 2);
    f.write(rec, 16);
    off += cnt;
  }
  for (uint32_t i = 0; i < nn; i++) {
    for (int e = b.nodes[i].head; e >= 0; e = b.edges[e].next) {
      uint8_t rec[8];
      uint32_t to = b.edges[e].to;
      uint16_t dm = b.edges[e].dist, pad = 0;
      memcpy(rec, &to, 4);
      memcpy(rec + 4, &dm, 2);
      memcpy(rec + 6, &pad, 2);
      f.write(rec, 8);
    }
  }
  f.close();
  return true;
}

}  // namespace

bool buildRoadFileFromOverpass(const char *jsonPath, bool loOnly, const char *outPath, uint32_t &outNodes,
                               uint32_t &outEdges, double stepM) {
  outNodes = outEdges = 0;
  Builder b;
  if (stepM <= 0.0) stepM = loOnly ? 100.0 : 35.0;
  if (!buildGraph(jsonPath, loOnly, b, stepM)) { freeBuilder(b); return false; }
  bool ok = writeRoadFile(outPath, b);
  outNodes = b.nNodes;
  outEdges = b.nEdges;
  freeBuilder(b);
  return ok;
}
