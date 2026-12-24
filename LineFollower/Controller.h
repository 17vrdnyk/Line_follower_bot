#pragma once

#include <stdint.h>

namespace lfr {
constexpr uint16_t tickMs = 5;
constexpr uint16_t gapMs = 120;
constexpr uint16_t searchMs = 650;
constexpr uint16_t finishMs = 1000;

struct Settings {
  float kp, ki, kd;
  uint8_t base;
};

enum Mode : uint8_t { WAIT, TRACK, CROSS, GAP, SEARCH, LOST, FINISH, IDLE };

struct Output {
  float error;
  int left, right;
  Mode mode;
};

inline float limit(float value, float bound) {
  return value > bound ? bound : (value < -bound ? -bound : value);
}

inline int motorPwm(float value) {
  // Round symmetrically. A decaying correction below half a PWM count
  // should produce matching wheel outputs on a straight.
  float bounded = limit(value, 255);
  return int(bounded + (bounded < 0 ? -0.5f : 0.5f));
}

// Bit (count-1) is the leftmost sensor. Negative is left of centre.
// Keep the original corner profiles, use a centroid for every other pattern.
inline float position(uint8_t mask, uint8_t count) {
  static const int8_t weights8[] = {-8, -5, -2, -1, 1, 2, 5, 8};
  static const int8_t weights5[] = {-3, -1, 0, 1, 3};
  if (count == 8) {
    switch (mask) {
      case 0xfe: case 0xfc: return -10;
      case 0x7f: case 0x3f: return  10;
      case 0xf8: case 0xf0: case 0xe0: return -9;
      case 0x1f: case 0x0f: case 0x07: return  9;
      case 0x60: case 0x70: case 0x78: return -8;
      case 0x06: case 0x0e: case 0x1e: return  8;
      case 0x30: return -5;
      case 0x0c: return  5;
    }
  } else {
    switch (mask) {
      case 0x14: return -6;
      case 0x05: return  6;
      case 0x1c: case 0x1e: return -3;
      case 0x07: case 0x0f: return  3;
      case 0x0c: return -1;
      case 0x06: return  1;
    }
  }
  const int8_t *weights = count == 8 ? weights8 : weights5;
  int sum = 0, active = 0;
  for (uint8_t i = 0; i < count; ++i) {
    if (mask & (1U << (count - 1 - i))) {
      sum += weights[i];
      ++active;
    }
  }
  return active ? float(sum) / active : 0;
}

class Controller {
  Mode mode = WAIT;
  uint32_t since = 0, previousTime = 0;
  int8_t lastSide = 0;
  bool seen = false, primed = false;
  float integral = 0, previous = 0, derivative = 0;

  Output bypass(Mode next, int left = 0, int right = 0) {
    resetPid();
    mode = next;
    return {0, left, right, next};
  }

public:
  void resetPid() {
    integral = derivative = previous = 0;
    primed = false;
  }

  Output step(uint32_t now, uint8_t mask, uint8_t count, const Settings &s) {
    // A terminal stop survives tuning commands and still emits telemetry.
    if (mode == FINISH || mode == LOST) return bypass(mode);
    if (!s.base) {
      seen = false;
      lastSide = 0;
      return bypass(IDLE);
    }
    if (mask == (1U << count) - 1) {
      if (mode != CROSS) since = now;
      if (now - since >= finishMs) return bypass(FINISH);
      // Avoid launching from rest on a solid finish marker.
      int drive = seen ? s.base : 0;
      return bypass(CROSS, drive, drive);
    }
    if (mask == 0) {
      if (!seen) return bypass(WAIT);
      if (mode != GAP && mode != SEARCH) since = now;
      uint32_t elapsed = now - since;
      int drive = s.base < 80 ? s.base : 80;
      if (elapsed < gapMs) return bypass(GAP, drive, drive);
      if (!lastSide || elapsed >= gapMs + searchMs) return bypass(LOST);
      int turn = drive * lastSide;
      return bypass(SEARCH, turn, -turn);
    }

    mode = TRACK;
    seen = true;
    float e = position(mask, count);
    if (e != 0) lastSide = e > 0 ? 1 : -1;

    // Gains are per nominal 5 ms tick. Bound the effect of late samples.
    uint32_t elapsed = now - previousTime;
    float dt = primed && elapsed ? (elapsed > 20 ? 20 : elapsed) / float(tickMs) : 1;
    float delta = primed ? (e - previous) / dt : 0;
    derivative += 0.35f * (delta - derivative);
    previous = e;
    previousTime = now;
    primed = true;

    // Store I in PWM units. Freeze growth at saturation, allow unwinding.
    float pd = s.kp * e + s.kd * derivative;
    float candidate = limit(integral + s.ki * e * dt, 40);
    float headroom = 255 - s.base;
    float requested = pd + candidate;
    bool pushingLimit = (e > 0 && requested > headroom) || (e < 0 && requested < -headroom);
    if (e == 0) integral *= 0.95f;
    else if (!pushingLimit || integral * e < 0) integral = candidate;
    float steer = pd + integral;
    // A positive error places the line on the right. Drive the left wheel faster.
    int left = motorPwm(s.base + steer);
    int right = motorPwm(s.base - steer);
    return {e, left, right, mode};
  }
};
}  // namespace lfr
