#pragma once
// IMU + GPS fusion for O-NAV (M5Stack Cardputer ADV, BMI270 6-axis IMU).
// Small state only: no large buffers.
#include <Arduino.h>
#include "gnss.h"

class MotionFusion {
 public:
  // Call once in setup() after M5Cardputer.begin().
  void begin();
  // Call every loop after gnss.poll().
  void update(uint32_t nowMs, const GnssFix &fix);

  bool imuOk() const { return imuOk_; }
  bool haveHeading() const { return headingValid_; }
  bool gpsFresh() const { return gpsFresh_; }
  bool deadReckoning() const { return drActive_; }
  // A usable position estimate: fresh GPS or short-term dead reckoning.
  bool live() const { return gpsFresh_ || drActive_; }
  // Last position exists (including stale after the dead-reckoning window).
  bool poseValid() const { return poseValid_; }
  bool stationary() const { return still_; }

  double lat() const { return lat_; }
  double lon() const { return lon_; }
  float speedKmh() const { return speedKmh_; }
  float headingDeg() const { return headingDeg_; }
  float turnRateDps() const { return turnRateDps_; }
  float altitude() const { return alt_; }
  float hdop() const { return hdop_; }
  uint32_t fixAgeMs() const { return fixAgeMs_; }
  // Walk steps counted from the accelerometer (for walking dead reckoning).
  uint32_t steps() const { return stepCount_; }
  // Learned walking step length, metres (starts at 0.72 m, adapts to GPS).
  float stepLenM() const { return stepLenM_; }

  // Breadcrumb path from gyro heading and step length (walking). Each crumb
  // is the move from the previous one in local metres: east (dx), north (dy).
  // Used for turn-correlation street matching (walk mode only).
  static const int CRUMB_N = 72;
  struct Crumb { float dx, dy; };
  int crumbCount() const { return crumbCnt_; }
  // Copy crumbs oldest first. Returns the number copied.
  int crumbs(Crumb *out, int maxN) const;

  // Route simulator (key I). A fake pose that replaces GPS and IMU output
  // while it is on, so guidance and voice can be tested indoors.
  void simSet(double lat, double lon, float speedKmh, float headingDeg);
  void simStop() { simOn_ = false; poseValid_ = false; gpsFresh_ = false; drActive_ = false; headingValid_ = false; }
  bool simActive() const { return simOn_; }

 private:
  bool imuOk_ = false;
  bool poseValid_ = false;
  bool gpsFresh_ = false;
  bool drActive_ = false;
  bool headingValid_ = false;

  double lat_ = 0, lon_ = 0;
  float speedKmh_ = 0;
  float headingDeg_ = 0;    // 0 = north, clockwise
  float turnRateDps_ = 0;   // clockwise positive deg/s
  float alt_ = 0, hdop_ = 99;
  uint32_t fixAgeMs_ = 999999;
  uint32_t lastGpsMs_ = 0;
  uint32_t lastFixSeenMs_ = 0;
  uint32_t lastImuMs_ = 0;
  uint32_t lastUpdateUs_ = 0;

  // Gravity vector in device frame (unit, points up), low-pass filtered.
  float upx_ = 0, upy_ = 0, upz_ = 1;
  bool upInit_ = false;
  // Gyro bias in device frame, deg/s.
  float bx_ = 0, by_ = 0, bz_ = 0;
  bool biasReady_ = false;
  int biasSamples_ = 0;
  // Stationary detection.
  bool still_ = false;
  float stillMs_ = 0;
  float accelDev_ = 0;
  // Short-term dead reckoning window.
  uint32_t drStartMs_ = 0;
  // Gyro yaw sign relative to compass heading (auto-corrected with GPS COG).
  int yawSign_ = -1;
  int signVotes_ = 0;
  float lastGpsCourse_ = -1;
  float gyroSinceGps_ = 0;
  float lastRawSpeed_ = 0;
  bool haveRawSpeed_ = false;
  int jumpRejects_ = 0;
  // Step detector: vertical step bounce around the 1 g gravity level.
  float gravLp_ = 1.0f;
  bool stepArmed_ = false;
  uint32_t stepCount_ = 0;
  uint32_t lastStepMs_ = 0;
  float stepDistM_ = 0.0f;  // step distance waiting to be moved in dead reckoning
  // Walking step length learned from GPS distance over counted steps.
  float stepLenM_ = 0.72f;
  double calGpsM_ = 0.0;     // good walking GPS distance in this window
  uint32_t calStepBase_ = 0; // stepCount_ at window start
  double calLat_ = 0, calLon_ = 0;
  bool calHave_ = false;
  // Breadcrumb ring buffer (gyro heading + step length).
  Crumb crumb_[CRUMB_N];
  int crumbHead_ = 0, crumbCnt_ = 0;
  uint32_t crumbLastMs_ = 0;
  // Route simulator: fake pose used instead of GPS/IMU while simOn_ is true.
  bool simOn_ = false;
  double simLat_ = 0, simLon_ = 0;
  float simSpeedKmh_ = 0, simHeadingDeg_ = 0;
};
