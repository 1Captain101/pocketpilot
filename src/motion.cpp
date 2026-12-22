#include "motion.h"
#include <M5Unified.h>
#include <math.h>

static const uint32_t GPS_STALE_MS = 3000;  // no new fix for this long -> GPS lost
static const uint32_t DR_MAX_MS = 9000;     // dead reckoning for at most 9 seconds
static const float DR_SPEED_DECAY = 0.03f;  // 3% speed loss per second loss of GPS

static inline float norm360(float a) {
  while (a >= 360.0f) a -= 360.0f;
  while (a < 0.0f) a += 360.0f;
  return a;
}
static inline float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void MotionFusion::begin() {
  imuOk_ = M5.Imu.isEnabled();
  if (imuOk_) {
    // Wake/read once. M5Unified already calibrated the offsets at M5.begin().
    M5.Imu.update();
  }
}

void MotionFusion::update(uint32_t now, const GnssFix &fix) {
  // ---- 1. Time step ----
  uint32_t us = micros();
  float dt = lastUpdateUs_ ? (float)(us - lastUpdateUs_) * 1e-6f : 0.01f;
  if (dt <= 0.0f) dt = 0.001f;
  if (dt > 0.2f) dt = 0.2f;
  lastUpdateUs_ = us;

  // ---- 2. Read IMU (BMI270 output: accel in g, gyro in deg/s) ----
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  bool imuSample = false;
  if (imuOk_) {
    if (now - lastImuMs_ >= 10) {  // ~100 Hz
      lastImuMs_ = now;
      M5.Imu.update();
      m5::IMU_Class::imu_data_t d;
      M5.Imu.getImuData(&d);
      ax = d.accel.x; ay = d.accel.y; az = d.accel.z;
      gx = d.gyro.x;  gy = d.gyro.y;  gz = d.gyro.z;
      float an = sqrtf(ax * ax + ay * ay + az * az);
      imuSample = (an > 0.3f && an < 4.0f);
    }
  }

  // Gravity direction in device frame. This gives tilt compensation for free:
  // the yaw rate is the gyro vector projected on the true vertical axis.
  float upx = upx_, upy = upy_, upz = upz_;
  float an = 1.0f;
  if (imuSample) {
    an = sqrtf(ax * ax + ay * ay + az * az);
    float nx = ax / an, ny = ay / an, nz = az / an;
    if (!upInit_) {
      upx = nx; upy = ny; upz = nz; upInit_ = true;
    } else {
      const float a = 0.08f;
      upx = (1.0f - a) * upx + a * nx;
      upy = (1.0f - a) * upy + a * ny;
      upz = (1.0f - a) * upz + a * nz;
      float un = sqrtf(upx * upx + upy * upy + upz * upz);
      if (un > 0.001f) { upx /= un; upy /= un; upz /= un; }
    }
    // How far the measured acceleration is from the 1 g gravity vector.
    accelDev_ = fabsf(an - 1.0f) * 0.5f;
    float dxg = ax - upx * an, dyg = ay - upy * an, dzg = az - upz * an;
    accelDev_ += sqrtf(dxg * dxg + dyg * dyg + dzg * dzg) * 0.5f;
  }
  upx_ = upx; upy_ = upy; upz_ = upz;

  // ---- 3. GPS state ----
  bool gpsOk = fix.valid && fix.lat > -90.0 && fix.lat < 90.0 &&
               fix.lon > -180.0 && fix.lon < 180.0 &&
               fix.fixMillis != 0 && (now - fix.fixMillis) <= GPS_STALE_MS;
  fixAgeMs_ = fix.fixMillis ? (now - fix.fixMillis) : 999999;
  bool newFix = gpsOk && (fix.fixMillis != lastFixSeenMs_) &&
                (now - lastFixSeenMs_ >= 150 || !poseValid_);

  // ---- 4. Gyro bias and stationary detection ----
  float gyroMag = sqrtf(gx * gx + gy * gy + gz * gz);
  float speedForStill = speedKmh_;
  if (gpsOk) speedForStill = fix.speedKmh;
  bool quiet = imuSample && gyroMag < 1.5f && accelDev_ < 0.07f &&
               speedForStill < 2.0f;
  if (quiet) stillMs_ += dt * 1000.0f;
  else stillMs_ = 0;
  if (stillMs_ > 700.0f) still_ = true;
  else if (stillMs_ == 0.0f) still_ = false;

  if (imuSample && quiet) {
    if (!biasReady_) {
      // Average the first second of rest to learn the gyro zero-rate offset.
      biasSamples_++;
      const float a = 1.0f / (float)biasSamples_;
      bx_ += (gx - bx_) * a;
      by_ += (gy - by_) * a;
      bz_ += (gz - bz_) * a;
      if (biasSamples_ >= 80) biasReady_ = true;
    } else {
      // Very slow tracking of bias drift when the device is at rest.
      const float a = 0.002f;
      bx_ += (gx - bx_) * a;
      by_ += (gy - by_) * a;
      bz_ += (gz - bz_) * a;
    }
  }
  if (still_ && imuSample) {
    // Freeze drift while stopped: hold heading and zero the yaw rate.
    turnRateDps_ = 0;
    speedKmh_ = 0;
    gyroSinceGps_ = 0;
  } else if (imuSample) {
    // Tilt-compensated yaw rate about vertical (right-hand rule around up).
    float omegaUp = upx * (gx - bx_) + upy * (gy - by_) + upz * (gz - bz_);
    turnRateDps_ = (float)yawSign_ * -omegaUp;  // clockwise positive
    if (fabsf(turnRateDps_) < 0.35f) turnRateDps_ = 0;  // small dead band
    if (headingValid_) {
      float change = turnRateDps_ * dt;
      headingDeg_ = norm360(headingDeg_ + change);
      gyroSinceGps_ += change;
    }
  } else if (still_) {
    turnRateDps_ = 0;
    speedKmh_ = 0;
  } else {
    turnRateDps_ = 0;
  }

  // ---- 5. GPS update: position, speed smoothing, COG correction ----
  bool courseOk = gpsOk && fix.speedKmh > 2.0f && isfinite(fix.course);
  if (gpsOk) {
    gpsFresh_ = true;
    drActive_ = false;
    alt_ = fix.alt;
    hdop_ = fix.hdop;

    if (newFix) {
      lastGpsMs_ = fix.fixMillis;
      lastFixSeenMs_ = fix.fixMillis;
      // Position snaps to the fresh GPS fix.
      lat_ = fix.lat;
      lon_ = fix.lon;
      poseValid_ = true;

      // Smooth GPS speed. Drop quickly when stopping, keep stop at zero.
      float raw = fix.speedKmh;
      if (raw < 1.0f) raw = 0.0f;
      if (!haveRawSpeed_) {
        speedKmh_ = raw;
        haveRawSpeed_ = true;
      } else {
        float a = (raw < speedKmh_) ? 0.60f : 0.45f;
        speedKmh_ += (raw - speedKmh_) * a;
        if (raw == 0.0f && speedKmh_ < 1.5f) speedKmh_ = 0.0f;
      }
      lastRawSpeed_ = raw;

      if (courseOk) {
        if (!headingValid_) {
          headingDeg_ = norm360(fix.course);
          headingValid_ = true;
        } else {
          float err = wrap180(fix.course - headingDeg_);
          // Auto-detect the gyro yaw sign using changes between GPS courses.
          if (lastGpsCourse_ >= 0 && fabsf(gyroSinceGps_) > 8.0f) {
            float gpsDelta = wrap180(fix.course - lastGpsCourse_);
            if (fabsf(gpsDelta) > 10.0f && fabsf(gpsDelta) < 120.0f &&
                fabsf(gyroSinceGps_) < 120.0f) {
              if (gpsDelta * gyroSinceGps_ < 0.0f) {
                signVotes_++;
                if (signVotes_ >= 3) {
                  yawSign_ = -yawSign_;
                  signVotes_ = 0;
                  headingDeg_ = norm360(fix.course);
                  gyroSinceGps_ = 0;
                }
              } else {
                signVotes_ = 0;
              }
            }
          }
          // Continuous drift correction: stronger while going straight, very
          // weak during a sharp turn so the gyro keeps the map instant.
          float gain = (fabsf(turnRateDps_) > 20.0f) ? 0.03f : 0.22f;
          if (fabsf(err) > 70.0f && fabsf(turnRateDps_) < 10.0f) gain = 0.55f;
          headingDeg_ = norm360(headingDeg_ + err * gain);
        }
        lastGpsCourse_ = fix.course;
        gyroSinceGps_ = 0;
      }
    }
  } else {
    gpsFresh_ = false;
    float dtSec = dt;
    if (!poseValid_ || !headingValid_ || lastGpsMs_ == 0) {
      drActive_ = false;
    } else {
      uint32_t lostMs = now - lastGpsMs_;
      if (lostMs <= DR_MAX_MS) {
        // ---- 6. Short-term dead reckoning ----
        if (!drActive_) { drActive_ = true; drStartMs_ = now; }
        if (!still_) {
          // Hold last GPS speed with a slow decay; gyro keeps turning heading.
          speedKmh_ *= expf(-DR_SPEED_DECAY * dtSec);
          if (speedKmh_ < 0.3f) speedKmh_ = 0.0f;
          float d = (speedKmh_ / 3.6f) * dtSec;  // metres this step
          if (d > 0.0f) {
            double rad = (double)headingDeg_ * 0.0174532925199433;
            lat_ += (d * cos(rad)) / 111320.0;
            double cosLat = cos(lat_ * 0.0174532925199433);
            if (cosLat < 0.05) cosLat = 0.05;
            lon_ += (d * sin(rad)) / (111320.0 * cosLat);
          }
        } else {
          speedKmh_ = 0.0f;
        }
      } else {
        // Dead-reckoning window over: keep the last estimate but stop moving.
        drActive_ = false;
        speedKmh_ = 0.0f;
      }
    }
  }

  // Without a fresh fix, do not keep a velocity that would keep driving the
  // dead-reckoning position forever if the device is actually parked.
  if (!gpsOk && !drActive_) {
    speedKmh_ = 0.0f;
    turnRateDps_ = 0.0f;
  }
}
