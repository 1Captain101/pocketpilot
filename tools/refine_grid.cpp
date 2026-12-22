// Rewrite an RD03 road file with a finer grid index.
// Node and edge data stay the same; only the node order (sorted by the new
// grid cells) and the grid offsets change. Low RAM: uses temp mmap files.
//
// Build: g++ -O2 -o refine_grid refine_grid.cpp
// Use:   ./refine_grid <file.bin> <newGridN>   (e.g. 512)
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>

#pragma pack(push, 1)
struct NodeRec { float lat, lon; uint32_t off; uint16_t cnt, pad; };
struct EdgeRec { uint32_t to; uint16_t dist, pad; };
struct Header {
  char magic[4];
  uint32_t n, e;
  uint16_t gn, res;
  float minLat, maxLat, minLon, maxLon;
};
#pragma pack(pop)
static_assert(sizeof(NodeRec) == 16, "node size");
static_assert(sizeof(EdgeRec) == 8, "edge size");
static_assert(sizeof(Header) == 32, "header size");

static void die(const char *msg) { fprintf(stderr, "error: %s\n", msg); exit(1); }

int main(int argc, char **argv) {
  if (argc != 3) { fprintf(stderr, "use: %s file.bin newGridN\n", argv[0]); return 2; }
  const char *path = argv[1];
  int G = atoi(argv[2]);
  if (G < 2 || G > 1024) die("grid must be 2..1024");

  FILE *fi = fopen(path, "rb");
  if (!fi) die("open input");
  Header h;
  if (fread(&h, sizeof(h), 1, fi) != 1 || memcmp(h.magic, "RD03", 4) != 0) die("not RD03");
  uint32_t K = h.n, E = h.e;
  uint16_t oldGn = h.gn;
  if (oldGn == 0 || oldGn > 1024) die("bad old grid");
  if (G == oldGn) { fprintf(stderr, "already grid %d\n", G); return 0; }
  uint64_t oldNodeBase = 32ull + ((uint64_t)oldGn * oldGn + 1) * 4;
  uint64_t oldEdgeBase = oldNodeBase + (uint64_t)K * sizeof(NodeRec);
  struct stat st;
  if (stat(path, &st) != 0) die("stat");
  if ((uint64_t)st.st_size != oldEdgeBase + (uint64_t)E * sizeof(EdgeRec)) die("bad file size");
  fclose(fi);

  int fd = open(path, O_RDONLY);
  if (fd < 0) die("open mmap input");
  const uint8_t *base = (const uint8_t *)mmap(nullptr, st.st_size, PROT_READ, MAP_SHARED, fd, 0);
  if (base == MAP_FAILED) die("mmap input");
  const NodeRec *nodes = (const NodeRec *)(base + oldNodeBase);
  const EdgeRec *edges = (const EdgeRec *)(base + oldEdgeBase);
  const uint16_t *cellCount = nullptr;

  uint32_t cells = (uint32_t)G * G;
  uint32_t *counts = (uint32_t *)calloc(cells, sizeof(uint32_t));
  uint32_t *start = (uint32_t *)malloc((cells + 1) * sizeof(uint32_t));
  uint32_t *cursor = (uint32_t *)malloc(cells * sizeof(uint32_t));
  if (!counts || !start || !cursor) die("oom small");

  double loSpan = (double)h.maxLon - h.minLon;
  double laSpan = (double)h.maxLat - h.minLat;
  if (loSpan <= 0 || laSpan <= 0) die("bad bbox");
  auto cellOf = [&](float la, float lo) -> uint32_t {
    int gx = (int)(((double)lo - h.minLon) / loSpan * G);
    int gy = (int)(((double)la - h.minLat) / laSpan * G);
    if (gx < 0) gx = 0; if (gx >= G) gx = G - 1;
    if (gy < 0) gy = 0; if (gy >= G) gy = G - 1;
    return (uint32_t)(gy * G + gx);
  };

  // 1. count nodes per new cell
  for (uint32_t i = 0; i < K; i++) counts[cellOf(nodes[i].lat, nodes[i].lon)]++;
  uint64_t acc = 0;
  for (uint32_t c = 0; c < cells; c++) { start[c] = (uint32_t)acc; cursor[c] = (uint32_t)acc; acc += counts[c]; }
  start[cells] = (uint32_t)acc;
  if (acc != K) die("node count mismatch");
  free(counts);
  if (K > 0xFFFFFFF0u) die("too many nodes");

  // 2. temp maps old->new and new->old
  size_t mapBytes = (size_t)K * 4;
  char t1[512], t2[512], tnew[512];
  snprintf(t1, sizeof(t1), "%s.o2n.tmp", path);
  snprintf(t2, sizeof(t2), "%s.n2o.tmp", path);
  snprintf(tnew, sizeof(tnew), "%s.new.tmp", path);
  int f1 = open(t1, O_RDWR | O_CREAT | O_TRUNC, 0644);
  int f2 = open(t2, O_RDWR | O_CREAT | O_TRUNC, 0644);
  if (f1 < 0 || f2 < 0) die("open temp");
  if (ftruncate(f1, mapBytes) != 0 || ftruncate(f2, mapBytes) != 0) die("ftruncate temp");
  uint32_t *o2n = (uint32_t *)mmap(nullptr, mapBytes, PROT_READ | PROT_WRITE, MAP_SHARED, f1, 0);
  uint32_t *n2o = (uint32_t *)mmap(nullptr, mapBytes, PROT_READ | PROT_WRITE, MAP_SHARED, f2, 0);
  if (o2n == MAP_FAILED || n2o == MAP_FAILED) die("mmap temp");

  // 3. assign new positions (stable: ascending old index inside each cell)
  for (uint32_t i = 0; i < K; i++) {
    uint32_t c = cellOf(nodes[i].lat, nodes[i].lon);
    uint32_t p = cursor[c]++;
    o2n[i] = p;
    n2o[p] = i;
  }
  free(cursor);

  // 4. write new file: header, grid, nodes (new order), edges (new order)
  FILE *fo1 = fopen(tnew, "wb");
  if (!fo1) die("open output");
  setvbuf(fo1, nullptr, _IOFBF, 1 << 20);
  Header nh = h;
  nh.gn = (uint16_t)G;
  nh.res = 0;
  if (fwrite(&nh, sizeof(nh), 1, fo1) != 1) die("write header");
  if (fwrite(start, sizeof(uint32_t), cells + 1, fo1) != (size_t)(cells + 1)) die("write grid");
  free(start);
  uint64_t nodeBase = 32ull + ((uint64_t)G * G + 1) * 4;
  uint64_t edgeBase = nodeBase + (uint64_t)K * sizeof(NodeRec);
  if (fseek(fo1, (long)nodeBase, SEEK_SET) != 0) die("seek nodes");
  FILE *fo2 = fopen(tnew, "r+b");
  if (!fo2) die("open output 2");
  setvbuf(fo2, nullptr, _IOFBF, 1 << 20);
  if (fseek(fo2, (long)edgeBase, SEEK_SET) != 0) die("seek edges");

  uint64_t edgeCur = 0;
  for (uint32_t j = 0; j < K; j++) {
    uint32_t old = n2o[j];
    NodeRec nd = nodes[old];
    uint32_t eoff = (uint32_t)edgeCur;
    if (edgeCur + nd.cnt > E) die("edge overflow");
    NodeRec out = nd;
    out.off = eoff;
    if (fwrite(&out, sizeof(out), 1, fo1) != 1) die("write node");
    for (uint16_t k = 0; k < nd.cnt; k++) {
      EdgeRec er = edges[nd.off + k];
      if (er.to >= K) die("bad edge target");
      er.to = o2n[er.to];
      if (fwrite(&er, sizeof(er), 1, fo2) != 1) die("write edge");
    }
    edgeCur += nd.cnt;
    if ((j & 0xFFFFF) == 0 && j) fprintf(stderr, "  %u / %u nodes\n", j, K);
  }
  if (edgeCur != E) die("edge count mismatch");
  if (fflush(fo1) != 0 || fflush(fo2) != 0) die("flush");
  fclose(fo1);
  fclose(fo2);
  munmap(o2n, mapBytes); munmap(n2o, mapBytes);
  close(f1); close(f2);
  unlink(t1); unlink(t2);
  munmap((void *)base, st.st_size);
  close(fd);

  // 5. swap in the new file
  if (rename(tnew, path) != 0) die("rename");
  fprintf(stderr, "done: %s grid %u -> %d, %u nodes, %u edges\n", path, oldGn, G, K, E);
  return 0;
}
