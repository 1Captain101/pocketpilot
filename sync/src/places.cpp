// Overpass JSON -> O-NAV places file pair (PLC1 dat + PIX1 idx).
// Small streaming parser: only keeps names, position and category from each
// element, so RAM stays low. Caps: MAX_PLACES records, MAX_KEYS index keys.
#include "places.h"
#include <SD.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

namespace {

const int KEY_LEN = 22;
const int MAX_PLACES = 1500;
const int MAX_KEYS = 3000;

struct __attribute__((packed)) IdxEnt {
  char key[KEY_LEN];
  uint32_t off;
  uint16_t rank;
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

int hex4(Reader &r) {
  int v = 0;
  for (int i = 0; i < 4; i++) {
    int c = r.gc();
    if (c < 0) { r.err = true; return 0; }
    int h = -1;
    if (c >= '0' && c <= '9') h = c - '0';
    else if (c >= 'a' && c <= 'f') h = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') h = c - 'A' + 10;
    if (h < 0) { r.err = true; return 0; }
    v = (v << 4) | h;
  }
  return v;
}

int utf8enc(unsigned cp, char *out) {
  if (cp < 0x80) { out[0] = (char)cp; return 1; }
  if (cp < 0x800) { out[0] = (char)(0xC0 | (cp >> 6)); out[1] = (char)(0x80 | (cp & 0x3F)); return 2; }
  if (cp < 0x10000) {
    out[0] = (char)(0xE0 | (cp >> 12));
    out[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
    out[2] = (char)(0x80 | (cp & 0x3F));
    return 3;
  }
  out[0] = (char)(0xF0 | (cp >> 18));
  out[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
  out[2] = (char)(0x80 | ((cp >> 6) & 0x3F));
  out[3] = (char)(0x80 | (cp & 0x3F));
  return 4;
}

// Read a JSON string. out may be short (or null) to drop the content.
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
      char ch = 0;
      bool special = true;
      switch (e) {
        case '"': ch = '"'; break;
        case '\\': ch = '\\'; break;
        case '/': ch = '/'; break;
        case 'b': ch = ' '; break;
        case 'f': ch = ' '; break;
        case 'n': ch = ' '; break;
        case 'r': ch = ' '; break;
        case 't': ch = ' '; break;
        case 'u': {
          unsigned cp = (unsigned)hex4(r);
          if (cp >= 0xD800 && cp <= 0xDBFF) {
            if (r.pk() == '\\') {
              r.gc();
              if (r.pk() == 'u') {
                r.gc();
                unsigned lo = (unsigned)hex4(r);
                if (lo >= 0xDC00 && lo <= 0xDFFF) cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
              }
            }
          }
          if (!out) continue;
          char tmp[4];
          int tl = utf8enc(cp, tmp);
          for (int i = 0; i < tl; i++) if (n < cap - 1) out[n++] = tmp[i];
          special = false;
          break;
        }
        default: break;
      }
      if (special) {
        if (out && n < cap - 1) out[n++] = ch;
      }
    } else {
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

const char *CATS[] = {"amenity", "shop", "tourism", "leisure", "railway", "public_transport", "aeroway", "highway"};

bool isCatKey(const char *k) {
  for (const char *c : CATS) if (!strcmp(k, c)) return true;
  return false;
}

// Lowercase ascii words from a UTF-8 string. Returns count, fills words[][20].
int asciiWords(const char *in, char words[][20], int maxWords) {
  int nw = 0, n = 0;
  for (const unsigned char *p = (const unsigned char *)in; *p; p++) {
    unsigned char c = *p;
    if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
      if (n < 19) words[nw][n++] = (char)c;
    } else if (n > 0) {
      words[nw][n] = 0;
      n = 0;
      if (++nw >= maxWords) return nw;
    }
  }
  if (n > 0 && nw < maxWords) {
    words[nw][n] = 0;
    nw++;
  }
  return nw;
}

bool hasNonAscii(const char *s) {
  for (const unsigned char *p = (const unsigned char *)s; *p; p++) if (*p >= 0x80) return true;
  return false;
}

struct St {
  char nm[72], en[72], zh[72], ck[24], cv[40];
  File dat;
  IdxEnt *ents = nullptr;
  uint32_t nPlaces = 0, nKeys = 0;
  bool full = false;
  bool writeFailed = false;
};

void clearFields(St &st) {
  st.nm[0] = st.en[0] = st.zh[0] = st.ck[0] = st.cv[0] = 0;
}

void parseTags(Reader &r, St &st) {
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
    if (!strcmp(k, "name")) readStr(r, st.nm, sizeof(st.nm));
    else if (!strcmp(k, "name:en")) readStr(r, st.en, sizeof(st.en));
    else if (!strcmp(k, "name:zh") || !strcmp(k, "name:zh-Hans")) readStr(r, st.zh, sizeof(st.zh));
    else if (isCatKey(k)) {
      char v[40] = "";
      if (r.pk() == '"') {
        readStr(r, v, sizeof(v));
        if (!st.ck[0] && v[0]) { strcpy(st.ck, k); strcpy(st.cv, v); }
      } else skipVal(r);
    } else skipVal(r);
    if (r.err) return;
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == '}') return;
    r.err = true;
    return;
  }
}

void parseCenter(Reader &r, double &lat, double &lon, bool &have) {
  if (!r.expect('{')) return;
  r.ws();
  if (r.pk() == '}') { r.gc(); return; }
  for (;;) {
    char k[24];
    readStr(r, k, sizeof(k));
    if (r.err) return;
    r.ws();
    if (r.gc() != ':') { r.err = true; return; }
    r.ws();
    if (!strcmp(k, "lat")) { lat = readNum(r); have = true; }
    else if (!strcmp(k, "lon")) { lon = readNum(r); have = true; }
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

void addKey(St &st, const char *k, uint32_t off, uint16_t rank, float lat, float lon) {
  if (!k[0] || st.nKeys >= MAX_KEYS) return;
  IdxEnt &e = st.ents[st.nKeys];
  memset(e.key, 0, KEY_LEN);
  for (int i = 0; i < KEY_LEN && k[i]; i++) e.key[i] = k[i];
  // drop duplicate keys for this same place
  for (uint32_t j = st.nKeys; j-- > 0;) {
    if (st.ents[j].off != off) break;
    if (memcmp(st.ents[j].key, e.key, KEY_LEN) == 0) return;
  }
  e.off = off;
  e.rank = rank;
  e.lat = lat;
  e.lon = lon;
  st.nKeys++;
}

void emit(St &st, double lat, double lon) {
  if (st.full || !st.nm[0] || !st.ck[0]) return;
  if (lat < -90 || lat > 90 || lon < -180 || lon > 180) return;
  if (st.nPlaces >= MAX_PLACES || st.nKeys >= MAX_KEYS) { st.full = true; return; }

  char en[64] = "", zh[64] = "";
  if (st.en[0]) strncpy(en, st.en, sizeof(en) - 1);
  if (st.zh[0]) strncpy(zh, st.zh, sizeof(zh) - 1);
  if (!st.en[0]) {
    if (hasNonAscii(st.nm)) {
      if (!zh[0]) strncpy(zh, st.nm, sizeof(zh) - 1);
    } else {
      strncpy(en, st.nm, sizeof(en) - 1);
    }
  } else if (!zh[0] && hasNonAscii(st.nm)) {
    strncpy(zh, st.nm, sizeof(zh) - 1);
  }

  // search words + index keys (ascii words of the English / ASCII name)
  char words[5][20];
  int nw = asciiWords(en[0] ? en : st.nm, words, 5);
  if (nw <= 0) return;  // no searchable ascii name: skip

  char srch[160] = "";
  int sl = 0;
  for (int i = 0; i < nw && sl < 150; i++) {
    if (i) srch[sl++] = ' ';
    int wl = (int)strlen(words[i]);
    if (sl + wl < 155) { memcpy(srch + sl, words[i], wl); sl += wl; }
  }
  srch[sl] = 0;
  if (nw > 1) {
    char joined[24] = "";
    int jl = 0;
    for (int i = 0; i < nw; i++) {
      int wl = (int)strlen(words[i]);
      if (jl + wl < 21) { memcpy(joined + jl, words[i], wl); jl += wl; }
    }
    joined[jl] = 0;
    if (joined[0] && sl + jl + 2 < (int)sizeof(srch)) {
      srch[sl++] = ' ';
      memcpy(srch + sl, joined, jl);
      srch[sl + jl] = 0;
    }
  }

  uint16_t rank = 350;
  uint8_t zoom = 17;
  const char *label = st.cv;
  if (!strcmp(st.ck, "highway")) { rank = 300; zoom = 16; label = "Road"; }
  else if (!strcmp(st.ck, "aeroway")) { rank = 600; zoom = 14; }
  else if (!strcmp(st.ck, "railway")) { rank = 600; zoom = 16; }
  else if (!strcmp(st.ck, "public_transport")) { rank = 500; zoom = 16; }
  else if (!strcmp(st.ck, "amenity")) { rank = 420; zoom = 17; }
  else if (!strcmp(st.ck, "shop")) { rank = 360; zoom = 17; }
  else if (!strcmp(st.ck, "tourism")) { rank = 460; zoom = 16; }
  else if (!strcmp(st.ck, "leisure")) { rank = 380; zoom = 17; }

  char det[64];
  char lab[40];
  strncpy(lab, label, sizeof(lab) - 1);
  lab[sizeof(lab) - 1] = 0;
  for (char *p = lab; *p; p++) if (*p == '_') *p = ' ';
  if (lab[0] >= 'a' && lab[0] <= 'z') lab[0] = (char)(lab[0] - 'a' + 'A');
  snprintf(det, sizeof(det), "%s · OSM", lab);

  // count keys first so we do not write a record we cannot index
  int keyCount = nw;
  if (nw > 1) keyCount++;
  if (st.nKeys + (uint32_t)keyCount > MAX_KEYS || st.nPlaces >= MAX_PLACES) { st.full = true; return; }

  uint32_t off = 8 + (uint32_t)st.dat.position();
  float flat = (float)lat, flon = (float)lon;
  uint8_t h[15];
  memcpy(h, &flat, 4);
  memcpy(h + 4, &flon, 4);
  memcpy(h + 8, &rank, 2);
  h[10] = zoom;
  h[11] = (uint8_t)strlen(en);
  h[12] = (uint8_t)strlen(zh);
  h[13] = (uint8_t)strlen(det);
  h[14] = (uint8_t)strlen(srch);
  if (st.dat.write(h, 15) != 15) st.writeFailed = true;
  if (h[11] && st.dat.write((const uint8_t *)en, h[11]) != h[11]) st.writeFailed = true;
  if (h[12] && st.dat.write((const uint8_t *)zh, h[12]) != h[12]) st.writeFailed = true;
  if (h[13] && st.dat.write((const uint8_t *)det, h[13]) != h[13]) st.writeFailed = true;
  if (h[14] && st.dat.write((const uint8_t *)srch, h[14]) != h[14]) st.writeFailed = true;

  for (int i = 0; i < nw && i < 4; i++) addKey(st, words[i], off, rank, flat, flon);
  if (nw > 1) {
    char joined[24] = "";
    int jl = 0;
    for (int i = 0; i < nw; i++) {
      int wl = (int)strlen(words[i]);
      if (jl + wl < 21) { memcpy(joined + jl, words[i], wl); jl += wl; }
    }
    joined[jl] = 0;
    addKey(st, joined, off, rank, flat, flon);
  }
  st.nPlaces++;
}

void parseElement(Reader &r, St &st) {
  if (!r.expect('{')) return;
  clearFields(st);
  double lat = 0, lon = 0;
  bool have = false;
  r.ws();
  if (r.pk() == '}') { r.gc(); return; }
  for (;;) {
    char k[24];
    readStr(r, k, sizeof(k));
    if (r.err) return;
    r.ws();
    if (r.gc() != ':') { r.err = true; return; }
    r.ws();
    if (!strcmp(k, "lat")) { lat = readNum(r); have = true; }
    else if (!strcmp(k, "lon")) { lon = readNum(r); have = true; }
    else if (!strcmp(k, "center")) parseCenter(r, lat, lon, have);
    else if (!strcmp(k, "tags")) parseTags(r, st);
    else skipVal(r);
    if (r.err) return;
    r.ws();
    int d = r.gc();
    if (d == ',') { r.ws(); continue; }
    if (d == '}') break;
    r.err = true;
    return;
  }
  if (have && st.nm[0] && st.ck[0]) emit(st, lat, lon);
}

int cmpEnt(const void *a, const void *b) {
  return memcmp(((const IdxEnt *)a)->key, ((const IdxEnt *)b)->key, KEY_LEN);
}

}  // namespace

bool buildPlacesFromOverpass(const char *jsonPath, const char *outDatPath, const char *outIdxPath,
                             uint32_t &outPlaces, uint32_t &outKeys) {
  outPlaces = outKeys = 0;
  File jf = SD.open(jsonPath, FILE_READ);
  if (!jf) return false;
  SD.remove(outDatPath);
  SD.remove(outIdxPath);
  St st;
  st.ents = (IdxEnt *)malloc(sizeof(IdxEnt) * MAX_KEYS);
  if (!st.ents) { jf.close(); return false; }
  st.dat = SD.open(outDatPath, FILE_WRITE);
  if (!st.dat) { free(st.ents); jf.close(); return false; }
  uint8_t hdr[8] = {'P', 'L', 'C', '1', 0, 0, 0, 0};
  st.dat.write(hdr, 8);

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
          parseElement(r, st);
          if (r.err || st.full) break;
          r.ws();
          int d = r.gc();
          if (d == ',') { r.ws(); continue; }
          if (d == ']') break;
          r.err = true;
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

  uint32_t places = st.nPlaces, keys = st.nKeys;
  // A full list (MAX_PLACES/MAX_KEYS reached on 5-10 km areas) is a normal
  // result: save what fits. Only a parse/write error or an empty list fails.
  if (places == 0 || st.writeFailed || r.err) {
    st.dat.close();
    SD.remove(outDatPath);
    free(st.ents);
    return false;
  }
  // write final count in dat header
  st.dat.seek(4);
  uint8_t cnt[4] = {(uint8_t)(places & 0xFF), (uint8_t)((places >> 8) & 0xFF), (uint8_t)((places >> 16) & 0xFF),
                    (uint8_t)((places >> 24) & 0xFF)};
  bool writeOk = st.dat.seek(4) && st.dat.write(cnt, 4) == 4;
  st.dat.close();

  qsort(st.ents, keys, sizeof(IdxEnt), cmpEnt);
  File ix = SD.open(outIdxPath, FILE_WRITE);
  if (!ix) { free(st.ents); SD.remove(outDatPath); SD.remove(outIdxPath); return false; }
  uint8_t ih[8] = {'P', 'I', 'X', '1', (uint8_t)(keys & 0xFF), (uint8_t)((keys >> 8) & 0xFF), (uint8_t)((keys >> 16) & 0xFF),
                   (uint8_t)((keys >> 24) & 0xFF)};
  writeOk = writeOk && ix.write(ih, 8) == 8;
  for (uint32_t i = 0; i < keys; i++) {
    uint8_t b[36];
    memcpy(b, st.ents[i].key, KEY_LEN);
    memcpy(b + 22, &st.ents[i].off, 4);
    memcpy(b + 26, &st.ents[i].rank, 2);
    memcpy(b + 28, &st.ents[i].lat, 4);
    memcpy(b + 32, &st.ents[i].lon, 4);
    if (ix.write(b, 36) != 36) writeOk = false;
  }
  ix.close();
  free(st.ents);
  if (!writeOk) { SD.remove(outDatPath); SD.remove(outIdxPath); return false; }
  outPlaces = places;
  outKeys = keys;
  return true;
}
