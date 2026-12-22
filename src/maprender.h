#pragma once


#include <M5Cardputer.h>

class MapRenderer {
 public:
  bool begin();


  bool render(M5Canvas &cv, double cx, double cy, int z);
  int lastSourceZ = -1;
  void clearCache();
  int packCount() const;
  bool drewAny = false;
  uint32_t readErrors = 0;
  uint32_t decodeErrors = 0;
  bool dark = false;

 private:
  bool exists(int z, int32_t x, int32_t y);
  bool renderOnce(M5Canvas &cv, double cx, double cy, int z);
  void markMissing(int z, int32_t x, int32_t y);
  bool drawTile(M5Canvas &cv, int z, int32_t fx, int32_t fy, int64_t sx, int64_t sy, int scale);
};

extern MapRenderer mapRenderer;
