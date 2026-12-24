#pragma once

#include "Controller.h"

namespace lfr {
// Accept unsigned fixed-point decimal values with at most three decimal places.
inline bool number(const char *&p, float &value, bool decimal) {
  if (*p < '0' || *p > '9') return false;
  int whole = 0;
  while (*p >= '0' && *p <= '9') {
    whole = whole * 10 + (*p++ - '0');
    if (whole > 255) return false;
  }
  int fraction = 0, divisor = 1;
  if (decimal && *p == '.') {
    ++p;
    if (*p < '0' || *p > '9') return false;
    while (*p >= '0' && *p <= '9') {
      if (divisor >= 1000) return false;
      fraction = fraction * 10 + (*p++ - '0');
      divisor *= 10;
    }
  }
  value = whole + float(fraction) / divisor;
  return true;
}

inline bool parse(const char *p, Settings &s) {
  float kp, ki, kd, base;
  if (*p++ != 'P' || !number(p, kp, true) || kp > 100 ||
      *p++ != ',' || *p++ != 'I' || !number(p, ki, true) || ki > 100 ||
      *p++ != ',' || *p++ != 'D' || !number(p, kd, true) || kd > 100 ||
      *p++ != ',' || *p++ != 'S' || !number(p, base, false) || *p) return false;
  s = {kp, ki, kd, uint8_t(base)};
  return true;
}

class Receiver {
  char buffer[48];
  uint8_t used = 0;
  uint32_t lastByte = 0;
  bool discard = false;
public:
  bool feed(char c, uint32_t now, Settings &s) {
    if (used && now - lastByte > 250) discard = true;
    lastByte = now;
    if (c == '\n') {
      if (used && buffer[used-1] == '\r') --used;
      buffer[used] = '\0';
      bool accepted = !discard && parse(buffer, s);
      used = 0;
      discard = false;
      return accepted;
    }
    if (!c || used >= sizeof(buffer) - 1) discard = true;
    if (!discard) buffer[used++] = c;
    return false;
  }
};
}  // namespace lfr
