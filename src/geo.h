#pragma once

#include <math.h>
#include <stdint.h>

namespace geo {

constexpr double PI_D = 3.14159265358979323846;
constexpr double MAX_LAT = 85.05112878;

inline double d2r(double d) { return d * PI_D / 180.0; }
inline double r2d(double r) { return r * 180.0 / PI_D; }

inline double worldSize(int z) { return 256.0 * (double)(1UL << z); }

inline void latLonToWorld(double lat, double lon, int z, double &wx, double &wy) {
  if (lat > MAX_LAT) lat = MAX_LAT;
  if (lat < -MAX_LAT) lat = -MAX_LAT;
  double n = worldSize(z);
  wx = (lon + 180.0) / 360.0 * n;
  double s = sin(d2r(lat));
  wy = (0.5 - log((1 + s) / (1 - s)) / (4 * PI_D)) * n;
}

inline void worldToLatLon(double wx, double wy, int z, double &lat, double &lon) {
  double n = worldSize(z);
  lon = wx / n * 360.0 - 180.0;
  double m = PI_D * (1 - 2 * wy / n);
  lat = r2d(atan(sinh(m)));
}

inline double metersPerPixel(double lat, int z) {
  return 156543.03392 * cos(d2r(lat)) / (double)(1UL << z);
}

inline double wrapLon(double lon) {
  while (lon > 180) lon -= 360;
  while (lon < -180) lon += 360;
  return lon;
}


inline double distM(double lat1, double lon1, double lat2, double lon2) {
  double x = d2r(lon2 - lon1) * cos(d2r((lat1 + lat2) / 2));
  double y = d2r(lat2 - lat1);
  return sqrt(x * x + y * y) * 6371000.0;
}

// ---------- GCJ-02 ----------
inline bool outOfChina(double lat, double lon) {
  return lon < 72.004 || lon > 137.8347 || lat < 0.8293 || lat > 55.8271;
}
inline double tLat(double x, double y) {
  double r = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * sqrt(fabs(x));
  r += (20.0 * sin(6.0 * x * PI_D) + 20.0 * sin(2.0 * x * PI_D)) * 2.0 / 3.0;
  r += (20.0 * sin(y * PI_D) + 40.0 * sin(y / 3.0 * PI_D)) * 2.0 / 3.0;
  r += (160.0 * sin(y / 12.0 * PI_D) + 320 * sin(y * PI_D / 30.0)) * 2.0 / 3.0;
  return r;
}
inline double tLon(double x, double y) {
  double r = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * sqrt(fabs(x));
  r += (20.0 * sin(6.0 * x * PI_D) + 20.0 * sin(2.0 * x * PI_D)) * 2.0 / 3.0;
  r += (20.0 * sin(x * PI_D) + 40.0 * sin(x / 3.0 * PI_D)) * 2.0 / 3.0;
  r += (150.0 * sin(x / 12.0 * PI_D) + 300.0 * sin(x / 30.0 * PI_D)) * 2.0 / 3.0;
  return r;
}
inline void wgs2gcj(double lat, double lon, double &glat, double &glon) {
  if (outOfChina(lat, lon)) { glat = lat; glon = lon; return; }
  const double a = 6378245.0, ee = 0.00669342162296594323;
  double dLat = tLat(lon - 105.0, lat - 35.0);
  double dLon = tLon(lon - 105.0, lat - 35.0);
  double radLat = d2r(lat);
  double magic = sin(radLat);
  magic = 1 - ee * magic * magic;
  double sm = sqrt(magic);
  dLat = (dLat * 180.0) / ((a * (1 - ee)) / (magic * sm) * PI_D);
  dLon = (dLon * 180.0) / (a / sm * cos(radLat) * PI_D);
  glat = lat + dLat;
  glon = lon + dLon;
}

}  // namespace geo
