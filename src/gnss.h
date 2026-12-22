#pragma once

#include <Arduino.h>

enum GnssSys : uint8_t { SYS_GPS = 0, SYS_BDS, SYS_GLO, SYS_GAL, SYS_QZS, SYS_SBAS, SYS_OTHER, SYS_COUNT };

struct SatInfo {
  uint8_t sys;
  uint16_t prn;
  int16_t el;
  int16_t az;
  int8_t snr;
  uint32_t t;
  uint32_t snrT;
};

struct GnssFix {
  bool valid = false;
  double lat = 0, lon = 0;
  float alt = 0;
  float speedKmh = 0;
  float course = 0;
  uint8_t satsUsed = 0;
  float hdop = 99;
  uint8_t quality = 0;
  uint32_t fixMillis = 0;
  bool timeValid = false;
  int year = 0, mon = 0, day = 0, hour = 0, minute = 0;
  float sec = 0;
  uint32_t timeMillis = 0;
};

class Gnss {
 public:
  static const int MAX_SATS = 72;

  void begin(HardwareSerial &s, int rx, int tx, uint32_t baud);
  void poll();
  void sendCmd(const char *body);  // CASIC $PCAS command, checksum added

  void autoDetectTick();
  uint32_t baud = 0;
  int rxPin = -1, txPin = -1;
  uint32_t bytes = 0;

  GnssFix fix;
  SatInfo sats[MAX_SATS];
  int satCount = 0;
  uint32_t sentences = 0;
  uint32_t lastByteMs = 0;

  int visibleCount(uint32_t maxAgeMs = 5000) const;
  int trackedCount(uint32_t maxAgeMs = 5000) const;

  bool utcNow(int &y, int &mo, int &d, int &h, int &mi, int &s) const;

  static uint8_t sysFromTalker(const char *t, int prn);
  static char sysLetter(uint8_t sys);
  static float orbitAltKm(uint8_t sys, int prn);

 private:
  HardwareSerial *ser = nullptr;
  uint32_t tryStart = 0;
  int tryIdx = 0;
  uint32_t sentencesAtTry = 0;
  char buf[128];
  int len = 0;
  bool locked = false;      // good NMEA seen: stop baud/RX-TX search
  bool configured = false;  // faster GPS settings sent
  void sendFastConfig();
  void handleLine(char *line);
  void parseRMC(char **f, int n);
  void parseGGA(char **f, int n);
  void parseGSV(const char *talker, char **f, int n);
  SatInfo *findOrAdd(uint8_t sys, uint16_t prn);
};

extern Gnss gnss;
