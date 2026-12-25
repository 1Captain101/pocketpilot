#include "maprender.h"
#include <SD.h>
#include <PNGdec.h>
#include "gnss.h"

MapRenderer mapRenderer;

static PNG *g_png = nullptr;
static File g_file;

static uint16_t COL_NODATA = 0xDEDB;
static uint16_t COL_NODATA2 = 0xCE79;
static const uint16_t COL_OUTSIDE = 0x18E7;


// Tile cache: state plus the tile's place in the pack file, so a tile that
// is found once does not get a second binary search when it is drawn.
struct CacheEnt { uint64_t key; uint32_t off, len; int8_t st; int8_t pi; };
static const int CACHE_N = 1024;
static CacheEnt g_cache[CACHE_N];

static inline uint64_t tkey(int z, int32_t x, int32_t y) {
  return ((uint64_t)(z + 1) << 56) | ((uint64_t)(uint32_t)x << 28) | (uint64_t)(uint32_t)y;
}
static inline int tslot(uint64_t k) {
  k ^= k >> 29; k *= 0xBF58476D1CE4E5B9ULL; k ^= k >> 32;
  return (int)(k & (CACHE_N - 1));
}

void MapRenderer::clearCache() { memset(g_cache, 0, sizeof(g_cache)); }




struct Pack { char path[40]; uint64_t kmin, kmax; uint32_t count; };
// A large Z19 tile area can span far more than 16 24 MB packs. Since the
// packer sorts by zoom, stopping early hides the highest zoom levels even
// though those files are present on the SD card. 128 entries cover 3 GB of
// default-sized packs while keeping the metadata footprint modest.
static const int MAX_TILE_PACKS = 128;
static Pack g_packs[MAX_TILE_PACKS];
static int g_packCount = 0;
static File g_packFile;
static int g_packOpen = -1;
static int g_hitPack = -1;
static uint32_t g_hitOff = 0, g_hitLen = 0;
// Last 16 index entries read from a pack. Binary search hits this block many
// times, so one SD read serves several steps.
static uint8_t g_blk[16 * 16];
static uint32_t g_blkBase = 0, g_blkCount = 0;
static int g_blkPack = -1;

static inline uint64_t pkey(int z, int32_t x, int32_t y) {
  return ((uint64_t)z << 48) | ((uint64_t)(uint32_t)x << 24) | (uint64_t)(uint32_t)y;
}

static File &packFile(int i) {
  if (g_packOpen != i) {
    if (g_packFile) g_packFile.close();
    g_packFile = SD.open(g_packs[i].path, FILE_READ);
    g_packOpen = i;
    g_blkPack = -1;
  }
  return g_packFile;
}

static void loadPacks() {
  g_packCount = 0;
  File dir = SD.open("/map/tiles");
  if (!dir || !dir.isDirectory()) return;
  for (File f = dir.openNextFile(); f && g_packCount < MAX_TILE_PACKS; f = dir.openNextFile()) {
    const char *n = f.name();
    const char *base = strrchr(n, '/');
    base = base ? base + 1 : n;
    size_t L = strlen(base);
    if (!f.isDirectory() && L > 4 && !strcasecmp(base + L - 4, ".pak")) {
      uint8_t h[8];
      if (f.read(h, 8) == 8 && !memcmp(h, "TPK1", 4)) {
        Pack &p = g_packs[g_packCount];
        memcpy(&p.count, h + 4, 4);
        if (p.count) {
          f.read((uint8_t *)&p.kmin, 8);
          f.seek(8 + (uint64_t)(p.count - 1) * 16);
          f.read((uint8_t *)&p.kmax, 8);
          snprintf(p.path, sizeof(p.path), "/map/tiles/%s", base);
          g_packCount++;
        }
      }
    }
    f.close();
  }
  dir.close();
}


static bool g_readErr = false;
static bool packFind(int z, int32_t x, int32_t y, int &pi, uint32_t &off, uint32_t &len) {
  uint64_t k = pkey(z, x, y);
  for (int i = 0; i < g_packCount; i++) {
    const Pack &p = g_packs[i];
    if (k < p.kmin || k > p.kmax) continue;
    File &f = packFile(i);
    if (!f) { g_readErr = true; g_packOpen = -1; g_blkPack = -1; continue; }
    uint32_t lo = 0, hi = p.count;
    uint8_t e[16];
    bool bad = false;
    while (lo < hi) {
      uint32_t mid = (lo + hi) / 2;
      if (g_blkPack == i && mid >= g_blkBase && mid < g_blkBase + g_blkCount) {
        memcpy(e, g_blk + (mid - g_blkBase) * 16, 16);
      } else {
        uint32_t base = mid & ~15u;
        uint32_t n = p.count - base; if (n > 16) n = 16;
        if (!f.seek(8 + (uint64_t)base * 16) || f.read(g_blk, (int)(n * 16)) != (int)(n * 16)) {
          g_readErr = true; g_blkPack = -1;
          f.close(); g_packOpen = -1;
          bad = true;
          break;
        }
        g_blkPack = i; g_blkBase = base; g_blkCount = n;
        memcpy(e, g_blk + (mid - base) * 16, 16);
      }
      uint64_t mk;
      memcpy(&mk, e, 8);
      if (mk == k) { pi = i; memcpy(&off, e + 8, 4); memcpy(&len, e + 12, 4); return true; }
      if (mk < k) lo = mid + 1; else hi = mid;
    }
    if (bad) continue;
  }
  return false;
}

int MapRenderer::packCount() const { return g_packCount; }

static void tilePath(char *out, int z, int32_t x, int32_t y) {
  sprintf(out, "/map/tiles/%d/%ld/%ld.png", z, (long)x, (long)y);
}


static uint64_t g_skip[24];
static int g_skipN = 0;

bool MapRenderer::exists(int z, int32_t x, int32_t y) {
  uint64_t k = tkey(z, x, y);
  for (int i = 0; i < g_skipN; i++) if (g_skip[i] == k) return false;
  CacheEnt &e = g_cache[tslot(k)];
  if (e.key == k && e.st) return e.st == 1;
  g_readErr = false;
  bool ok = false;
  int pi = -1; uint32_t off = 0, len = 0;
  char p[48];
  tilePath(p, z, x, y);
  if (g_packCount) ok = packFind(z, x, y, pi, off, len);
  if (!ok) { ok = SD.exists(p); pi = -1; }
  if (!ok && g_readErr) { readErrors++; return false; }
  e.key = k;
  e.st = ok ? 1 : 2;
  e.pi = ok ? (int8_t)pi : -1;
  e.off = off; e.len = len;
  return ok;
}

void MapRenderer::markMissing(int z, int32_t x, int32_t y) {
  uint64_t k = tkey(z, x, y);
  CacheEnt &e = g_cache[tslot(k)];
  e.key = k;
  e.st = 2;
}



static File *g_src = nullptr;
static uint32_t g_base = 0, g_len = 0;
static int32_t g_pos = 0;
static bool g_fromPack = false;

static void *pngOpen(const char *name, int32_t *size) {
  if (g_fromPack) {
    g_src = &packFile(g_hitPack);
    if (!*g_src) return nullptr;
    g_base = g_hitOff;
    g_len = g_hitLen;
    g_src->seek(g_base);
    g_pos = 0;
    *size = g_len;
    return g_src;
  }
  g_file = SD.open(name, FILE_READ);
  if (!g_file) return nullptr;
  g_src = &g_file;
  g_base = 0;
  g_len = g_file.size();
  *size = g_len;
  return &g_file;
}
static void pngClose(void *h) {
  if (!g_fromPack) { File *f = (File *)h; if (f) f->close(); }
}
static int32_t pngRead(PNGFILE *pf, uint8_t *b, int32_t len) {
  File *f = (File *)pf->fHandle;
  if (g_fromPack) {
    int32_t remain = (int32_t)g_len - g_pos;
    if (len > remain) len = remain;
    if (len <= 0) return 0;
  }
  int32_t n = f->read(b, len);
  if (n > 0) g_pos += n;
  return n;
}
static int32_t pngSeek(PNGFILE *pf, int32_t pos) {
  File *f = (File *)pf->fHandle;
  if (!f->seek(g_base + pos)) return -1;
  g_pos = pos;
  return pos;
}



static void darkenLine(uint16_t *px, int n) {
  for (int i = 0; i < n; i++) {
    uint16_t c = (px[i] >> 8) | (px[i] << 8);
    int r = ((c >> 11) & 31) << 3, g = ((c >> 5) & 63) << 2, b = (c & 31) << 3;
    int L = (r * 77 + g * 150 + b * 29) >> 8;
    int Ld = 28 + (((255 - L) * 160) >> 8);
    int d = Ld - L;
    r += d; g += d; b += d;
    r = r < 0 ? 0 : (r > 255 ? 255 : r);
    g = g < 0 ? 0 : (g > 255 ? 255 : g);
    b = b < 0 ? 0 : (b > 255 ? 255 : b);
    c = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
    px[i] = (c >> 8) | (c << 8);
  }
}

struct DrawCtx {
  uint16_t *buf;
  int W, H;
  int64_t sx, sy;
  int scale;
  bool quit;
  bool dark;
  uint16_t line[320];
};
static DrawCtx g_ctx;

static int pngDraw(PNGDRAW *d) {
  DrawCtx *c = (DrawCtx *)d->pUser;
  if ((d->y & 15) == 0) gnss.poll();
  int64_t y0 = c->sy + (int64_t)d->y * c->scale;
  int64_t y1 = y0 + c->scale;
  if (y0 >= c->H) { c->quit = true; return 0; }
  if (y1 <= 0) return 1;
  int64_t tw = (int64_t)d->iWidth * c->scale;
  int xa = (int)(c->sx > 0 ? c->sx : 0);
  int64_t xe = c->sx + tw;
  int xb = (int)(xe < c->W ? xe : c->W);
  if (xa >= xb) return 1;
  g_png->getLineAsRGB565(d, c->line, PNG_RGB565_BIG_ENDIAN, 0xffffffff);
  if (c->dark) darkenLine(c->line, d->iWidth);
  int ya = (int)(y0 > 0 ? y0 : 0);
  int yb = (int)(y1 < c->H ? y1 : c->H);
  uint16_t *row = c->buf + ya * c->W;
  if (c->scale == 1) {
    memcpy(row + xa, c->line + (xa - c->sx), (xb - xa) * 2);
  } else {
    for (int x = xa; x < xb; x++) row[x] = c->line[(int)((x - c->sx) / c->scale)];
  }
  for (int y = ya + 1; y < yb; y++) memcpy(c->buf + y * c->W + xa, row + xa, (xb - xa) * 2);
  return 1;
}

bool MapRenderer::begin() {
  clearCache();
  loadPacks();
  g_png = new (std::nothrow) PNG();
  return g_png != nullptr;
}

bool MapRenderer::drawTile(M5Canvas &cv, int z, int32_t fx, int32_t fy, int64_t sx, int64_t sy, int scale) {
  if (!g_png) return false;
  char p[48];
  tilePath(p, z, fx, fy);
  g_fromPack = false;
  uint64_t k = tkey(z, fx, fy);
  CacheEnt &ce = g_cache[tslot(k)];
  if (ce.key == k && ce.st == 1 && ce.pi >= 0) {
    g_hitPack = ce.pi; g_hitOff = ce.off; g_hitLen = ce.len;
    g_fromPack = true;
  } else if (g_packCount) {
    if (packFind(z, fx, fy, g_hitPack, g_hitOff, g_hitLen)) g_fromPack = true;
  }
  int rc = g_png->open(p, pngOpen, pngClose, pngRead, pngSeek, pngDraw);
  if (rc != PNG_SUCCESS) return false;
  if (g_png->getWidth() > 320) { g_png->close(); return false; }
  g_ctx.buf = (uint16_t *)cv.getBuffer();
  g_ctx.W = cv.width();
  g_ctx.H = cv.height();
  g_ctx.sx = sx;
  g_ctx.sy = sy;
  g_ctx.scale = scale;
  g_ctx.quit = false;
  g_ctx.dark = dark;
  rc = g_png->decode(&g_ctx, 0);
  g_png->close();
  return rc == PNG_SUCCESS || g_ctx.quit;
}

static inline int64_t floorDiv(int64_t a, int64_t b) {
  int64_t q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) q--;
  return q;
}
static inline int64_t posMod(int64_t a, int64_t m) {
  int64_t r = a % m;
  return r < 0 ? r + m : r;
}

struct Src { int8_t z; int64_t ptx, pty; int32_t fx, fy; int64_t sx, sy; int scale; };

bool MapRenderer::render(M5Canvas &cv, double cx, double cy, int z) {
  g_skipN = 0;
  bool failed = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    failed = renderOnce(cv, cx, cy, z);
    if (!failed) break;
  }
  g_skipN = 0;
  return failed;
}

bool MapRenderer::renderOnce(M5Canvas &cv, double cx, double cy, int z) {
  const int W = cv.width(), H = cv.height();
  int64_t L = (int64_t)floor(cx - W / 2.0);
  int64_t T = (int64_t)floor(cy - H / 2.0);
  int64_t n = 1LL << z;

  COL_NODATA = dark ? 0x2104 : 0xDEDB;
  COL_NODATA2 = dark ? 0x18C3 : 0xCE79;

  cv.fillSprite(COL_NODATA);
  for (int y = 0; y < H; y += 8)
    for (int x = ((y / 8) & 1) * 8; x < W; x += 16) cv.fillRect(x, y, 8, 8, COL_NODATA2);

  Src list[24];
  int cnt = 0;
  int64_t tx0 = floorDiv(L, 256), tx1 = floorDiv(L + W - 1, 256);
  int64_t ty0 = floorDiv(T, 256), ty1 = floorDiv(T + H - 1, 256);
  lastSourceZ = -1;
  drewAny = false;
  int64_t ctx = floorDiv((int64_t)cx, 256), cty = floorDiv((int64_t)cy, 256);

  for (int64_t ty = ty0; ty <= ty1; ty++) {
    for (int64_t tx = tx0; tx <= tx1; tx++) {
      if (ty < 0 || ty >= n) {
        cv.fillRect((int32_t)(tx * 256 - L), (int32_t)(ty * 256 - T), 256, 256, COL_OUTSIDE);
        continue;
      }
      for (int zz = z; zz >= 0; zz--) {
        int shift = z - zz;
        int64_t ptx = floorDiv(tx, 1LL << shift);
        int64_t pty = ty >> shift;
        int64_t m = 1LL << zz;
        int32_t fx = (int32_t)posMod(ptx, m), fy = (int32_t)pty;
        if (!exists(zz, fx, fy)) continue;
        if (tx == ctx && ty == cty) lastSourceZ = zz;
        bool dup = false;
        for (int i = 0; i < cnt; i++)
          if (list[i].z == zz && list[i].ptx == ptx && list[i].pty == pty) { dup = true; break; }
        if (!dup && cnt < 24) {
          int scale = 1 << shift;
          Src &s = list[cnt++];
          s.z = zz; s.ptx = ptx; s.pty = pty; s.fx = fx; s.fy = fy;
          s.scale = scale;
          s.sx = ptx * 256 * scale - L;
          s.sy = pty * 256 * scale - T;
        }
        break;
      }
    }
  }

  for (int i = 1; i < cnt; i++) {
    Src t = list[i];
    int j = i - 1;
    while (j >= 0 && list[j].z > t.z) { list[j + 1] = list[j]; j--; }
    list[j + 1] = t;
  }
  bool failed = false;
  if (cnt) drewAny = true;
  for (int i = 0; i < cnt; i++) {
    Src &s = list[i];
    if (!drawTile(cv, s.z, s.fx, s.fy, s.sx, s.sy, s.scale)) {
      decodeErrors++;
      if (g_skipN < 24) g_skip[g_skipN++] = tkey(s.z, s.fx, s.fy);
      if (g_packFile) {       g_packFile.close(); }
      g_packOpen = -1; g_blkPack = -1;
      failed = true;
    }
  }
  return failed;
}
