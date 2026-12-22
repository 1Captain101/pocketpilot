#pragma once

#include <stdint.h>

struct PlaceRec {
  float lat, lon;
  uint16_t rank;
  uint8_t zoom;
  char en[64];
  char zh[64];
  char det[128];
  float distKm;
  float score;
};

class PlaceSearch {
 public:
  bool begin();
  bool ok() const { return ready; }

  int search(const char *q, bool hasPos, double lat, double lon, PlaceRec *out, int maxOut);
  int nearby(double lat, double lon, PlaceRec *out, int maxOut);
  uint32_t count() const { return idxCount; }

 private:
  bool ready = false;
  uint32_t idxCount = 0;
};

extern PlaceSearch placeSearch;
