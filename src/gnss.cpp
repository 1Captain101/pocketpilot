#include "gnss.h"

Gnss gnss;

void Gnss::begin(HardwareSerial &s, int rx, int tx, uint32_t b) {
  ser = &s;
  rxPin = rx; txPin = tx; baud = b;
  // 2 KB is enough for many 5 Hz NMEA lines (about 100 bytes each) and
  // leaves 6 KB more free RAM than the old 8 KB buffer.
  ser->setRxBufferSize(2048);
  ser->begin(baud, SERIAL_8N1, rx, tx);
  tryStart = millis();
  sentencesAtTry = sentences;
  locked = false;
  configured = false;
  // Send the fast-start setup at once at the start baud. At a wrong baud
  // the module ignores these bytes, so it is safe to repeat on each try.
  sendFastConfig();
}

// Send a CASIC config sentence. body is between '$' and '*' (no checksum).
void Gnss::sendCmd(const char *body) {
  if (!ser) return;
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
  char line[80];
  int n = snprintf(line, sizeof(line), "$%s*%02X\r\n", body, cs);
  if (n > 0 && n < (int)sizeof(line)) ser->write((const uint8_t *)line, n);
}

void Gnss::autoDetectTick() {
  if (!ser) return;
  if (sentences > sentencesAtTry) {
    if (!locked) { locked = true; }
    return;
  }
  if (locked) return;
  // Short first probe: the module is often at 9600 baud by default and a
  // 3.5 s wait made satellite start feel slow. 1.5 s is enough for one NMEA
  // burst, so 115200 then 9600 are tried in about 3 s total.
  if (millis() - tryStart < 1500) return;
  static const uint32_t BAUDS[] = {115200, 9600, 38400, 57600};
  tryIdx = (tryIdx + 1) % 8;
  uint32_t b = BAUDS[tryIdx % 4];
  if (tryIdx == 0 || tryIdx == 4) { int t = rxPin; rxPin = txPin; txPin = t; }
  ser->end();
  baud = b;
  ser->setRxBufferSize(2048);
  ser->begin(baud, SERIAL_8N1, rxPin, txPin);
  len = 0;
  tryStart = millis();
  sentencesAtTry = sentences;
  configured = false;
  sendFastConfig();
}

// Ask the ATGM336H for GPS + BeiDou + GLONASS and 5 Hz fixes as soon as the
// UART opens, without waiting for the first full NMEA sentence. More
// satellites and more fixes per second give a faster, steadier first fix.
void Gnss::sendFastConfig() {
  if (configured) return;
  configured = true;
  sendCmd("PCAS04,7");                  // GPS + BeiDou + GLONASS
  sendCmd("PCAS02,200");                // 5 Hz update rate
  sendCmd("PCAS03,1,0,0,1,1,0,0,0");    // GGA, GSV, RMC only
}

void Gnss::poll() {
  if (!ser) return;
  int avail = ser->available();
  while (avail-- > 0) {
    int c = ser->read();
    if (c < 0) break;
    bytes++;
    if (c == '$') { len = 0; buf[len++] = '$'; continue; }
    if (c == '\r') continue;
    if (c == '\n') {
      if (len > 6) { buf[len] = 0; handleLine(buf); }
      len = 0;
      continue;
    }
    if (len > 0 && len < (int)sizeof(buf) - 1) buf[len++] = (char)c;
    else len = 0;
  }
}

static int hexv(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void Gnss::handleLine(char *line) {

  char *star = strchr(line, '*');
  if (!star || !star[1] || !star[2]) return;
  uint8_t cs = 0;
  for (char *p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
  int h1 = hexv(star[1]), h2 = hexv(star[2]);
  if (h1 < 0 || h2 < 0 || cs != (uint8_t)(h1 * 16 + h2)) return;
  *star = 0;

  char *f[32];
  int n = 0;
  f[n++] = line;
  for (char *p = line; *p && n < 32; p++) {
    if (*p == ',') { *p = 0; f[n++] = p + 1; }
  }
  if (strlen(f[0]) < 6) return;
  sentences++;
  lastByteMs = millis();
  char talker[3] = {f[0][1], f[0][2], 0};
  const char *type = f[0] + 3;
  if (!strcmp(type, "RMC")) parseRMC(f, n);
  else if (!strcmp(type, "GGA")) parseGGA(f, n);
  else if (!strcmp(type, "GSV")) parseGSV(talker, f, n);
}

static bool parseLatLon(const char *v, const char *hemi, double &out) {
  if (!v || !*v || !hemi || !*hemi) return false;
  double raw = atof(v);
  int deg = (int)(raw / 100);
  double mins = raw - deg * 100;
  out = deg + mins / 60.0;
  if (*hemi == 'S' || *hemi == 'W') out = -out;
  return true;
}

void Gnss::parseRMC(char **f, int n) {
  if (n < 10) return;

  if (strlen(f[1]) >= 6 && strlen(f[9]) == 6) {
    fix.hour = (f[1][0] - '0') * 10 + (f[1][1] - '0');
    fix.minute = (f[1][2] - '0') * 10 + (f[1][3] - '0');
    fix.sec = atof(f[1] + 4);
    fix.day = (f[9][0] - '0') * 10 + (f[9][1] - '0');
    fix.mon = (f[9][2] - '0') * 10 + (f[9][3] - '0');
    fix.year = 2000 + (f[9][4] - '0') * 10 + (f[9][5] - '0');
    fix.timeValid = fix.year >= 2024 && fix.mon >= 1 && fix.mon <= 12;
    fix.timeMillis = millis();
  }
  bool ok = f[2][0] == 'A';
  double lat, lon;
  if (ok && parseLatLon(f[3], f[4], lat) && parseLatLon(f[5], f[6], lon)) {
    fix.lat = lat;
    fix.lon = lon;
    fix.valid = true;
    fix.fixMillis = millis();
    if (*f[7]) fix.speedKmh = atof(f[7]) * 1.852f;
    if (*f[8]) fix.course = atof(f[8]);
  } else if (!ok) {
    fix.valid = false;
  }
}

void Gnss::parseGGA(char **f, int n) {
  if (n < 10) return;
  fix.quality = atoi(f[6]);
  fix.satsUsed = atoi(f[7]);
  if (*f[8]) fix.hdop = atof(f[8]);
  if (*f[9]) fix.alt = atof(f[9]);
  double lat, lon;
  if (fix.quality > 0 && parseLatLon(f[2], f[3], lat) && parseLatLon(f[4], f[5], lon)) {
    fix.lat = lat;
    fix.lon = lon;
    fix.valid = true;
    fix.fixMillis = millis();
  }
}

uint8_t Gnss::sysFromTalker(const char *t, int prn) {
  if (!strcmp(t, "GP")) {
    if (prn >= 33 && prn <= 64) return SYS_SBAS;
    if (prn >= 193 && prn <= 202) return SYS_QZS;
    return SYS_GPS;
  }
  if (!strcmp(t, "BD") || !strcmp(t, "GB")) return SYS_BDS;
  if (!strcmp(t, "GL")) return SYS_GLO;
  if (!strcmp(t, "GA")) return SYS_GAL;
  if (!strcmp(t, "GQ") || !strcmp(t, "QZ")) return SYS_QZS;
  if (!strcmp(t, "GN")) {
    if (prn <= 32) return SYS_GPS;
    if (prn >= 65 && prn <= 96) return SYS_GLO;
    if (prn >= 201 && prn <= 263) return SYS_BDS;
    if (prn >= 301 && prn <= 336) return SYS_GAL;
  }
  return SYS_OTHER;
}

char Gnss::sysLetter(uint8_t sys) {
  switch (sys) {
    case SYS_GPS: return 'G';
    case SYS_BDS: return 'C';
    case SYS_GLO: return 'R';
    case SYS_GAL: return 'E';
    case SYS_QZS: return 'J';
    case SYS_SBAS: return 'S';
    default: return '?';
  }
}


float Gnss::orbitAltKm(uint8_t sys, int prn) {
  switch (sys) {
    case SYS_GPS: return 20200;
    case SYS_GLO: return 19100;
    case SYS_GAL: return 23222;
    case SYS_QZS: return 35786;
    case SYS_SBAS: return 35786;
    case SYS_BDS:

      if (prn <= 5 || (prn >= 59 && prn <= 63)) return 35786;
      if ((prn >= 6 && prn <= 10) || prn == 13 || prn == 16 || prn == 31 || (prn >= 38 && prn <= 40) || prn == 56)
        return 35786;
      return 21528;
    default: return 20200;
  }
}

SatInfo *Gnss::findOrAdd(uint8_t sys, uint16_t prn) {
  uint32_t now = millis();
  int oldest = -1;
  uint32_t oldestAge = 0;
  for (int i = 0; i < satCount; i++) {
    if (sats[i].sys == sys && sats[i].prn == prn) return &sats[i];
    uint32_t age = now - sats[i].t;
    if (age > oldestAge) { oldestAge = age; oldest = i; }
  }
  if (satCount < MAX_SATS) {
    SatInfo *s = &sats[satCount++];
    memset(s, 0, sizeof(*s));
    s->sys = sys; s->prn = prn;
    return s;
  }
  if (oldest >= 0 && oldestAge > 3000) {
    SatInfo *s = &sats[oldest];
    memset(s, 0, sizeof(*s));
    s->sys = sys; s->prn = prn;
    return s;
  }
  return nullptr;
}

void Gnss::parseGSV(const char *talker, char **f, int n) {

  uint32_t now = millis();
  for (int i = 4; i + 2 < n; i += 4) {
    if (!*f[i]) continue;
    int prn = atoi(f[i]);
    if (prn <= 0) continue;
    uint8_t sys = sysFromTalker(talker, prn);
    SatInfo *s = findOrAdd(sys, prn);
    if (!s) continue;
    s->el = *f[i + 1] ? atoi(f[i + 1]) : -1;
    s->az = *f[i + 2] ? atoi(f[i + 2]) : -1;
    int snr = (i + 3 < n && *f[i + 3]) ? atoi(f[i + 3]) : 0;

    if (snr >= s->snr || now - s->snrT > 1500) { s->snr = snr; s->snrT = now; }
    s->t = now;
  }
}

int Gnss::visibleCount(uint32_t maxAgeMs) const {
  uint32_t now = millis();
  int c = 0;
  for (int i = 0; i < satCount; i++)
    if (now - sats[i].t < maxAgeMs) c++;
  return c;
}

int Gnss::trackedCount(uint32_t maxAgeMs) const {
  uint32_t now = millis();
  int c = 0;
  for (int i = 0; i < satCount; i++)
    if (now - sats[i].t < maxAgeMs && sats[i].snr > 0) c++;
  return c;
}

static bool isLeap(int y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }
static int daysInMonth(int y, int m) {
  static const int d[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return (m == 2 && isLeap(y)) ? 29 : d[m - 1];
}

bool Gnss::utcNow(int &y, int &mo, int &d, int &h, int &mi, int &s) const {
  if (!fix.timeValid) return false;
  long total = (long)fix.hour * 3600 + fix.minute * 60 + (long)fix.sec + (long)((millis() - fix.timeMillis) / 1000);
  y = fix.year; mo = fix.mon; d = fix.day;
  while (total >= 86400) {
    total -= 86400;
    if (++d > daysInMonth(y, mo)) { d = 1; if (++mo > 12) { mo = 1; y++; } }
  }
  h = total / 3600; mi = (total / 60) % 60; s = total % 60;
  return true;
}
