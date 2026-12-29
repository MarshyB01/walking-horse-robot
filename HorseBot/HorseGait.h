#pragma once
// Leg geometry and walking gait, kept free of Arduino calls so it can be
// tested on a PC. Lengths are in millimetres, angles in degrees.
#include <math.h>

const float THIGH_MM = 76.2f;  // 3.00 in
const float SHIN_MM = 69.85f;  // 2.75 in

struct LegAngles {
  float hip;   // 0 = thigh straight down, positive = thigh swings forward
  float knee;  // 0 = leg straight, positive = shin folds backward
};

struct FootPoint {
  float x;  // forward of the hip
  float z;  // below the hip
};

inline FootPoint footPosition(LegAngles a) {
  const float rad = 3.14159265f / 180.0f;
  float h = a.hip * rad, s = (a.hip - a.knee) * rad;
  return {THIGH_MM * sinf(h) + SHIN_MM * sinf(s),
          THIGH_MM * cosf(h) + SHIN_MM * cosf(s)};
}

// Returns false (and leaves out unchanged) if the foot cannot reach the point.
inline bool solveLeg(FootPoint p, LegAngles& out) {
  const float deg = 180.0f / 3.14159265f;
  float d2 = p.x * p.x + p.z * p.z;
  float c = (d2 - THIGH_MM * THIGH_MM - SHIN_MM * SHIN_MM) /
            (2.0f * THIGH_MM * SHIN_MM);
  if (c < -1.0f || c > 1.0f) return false;
  float knee = acosf(c);
  float hip = atan2f(p.x, p.z) +
              atan2f(SHIN_MM * sinf(knee), THIGH_MM + SHIN_MM * cosf(knee));
  out = {hip * deg, knee * deg};
  return true;
}

struct GaitSettings {
  float standHeight = 132.0f;  // hip to ground
  float stride = 36.0f;        // how far each foot travels per step
  float lift = 16.0f;          // how high the foot clears the ground
  float period = 2.4f;         // seconds per full cycle
};

enum Leg { FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT, LEG_COUNT };

// Walking order: back left, front left, back right, front right.
// Each foot is in the air for 1/4 of the cycle, so three stay on the ground.
const float SWING_START[LEG_COUNT] = {0.25f, 0.75f, 0.0f, 0.5f};
const float SWING_FRACTION = 0.25f;

// phase runs 0..1 over one cycle. direction is 1 (forward) or -1 (backward).
// amount (0..1) scales the step so walking can start and stop smoothly.
inline FootPoint gaitFoot(Leg leg, float phase, const GaitSettings& g,
                          float direction, float amount) {
  float t = phase - SWING_START[leg];
  t -= floorf(t);
  float half = 0.5f * g.stride * direction * amount;
  if (t < SWING_FRACTION) {
    float s = t / SWING_FRACTION;
    float ease = 0.5f - 0.5f * cosf(3.14159265f * s);
    return {-half + 2.0f * half * ease,
            g.standHeight - g.lift * amount * sinf(3.14159265f * s)};
  }
  float s = (t - SWING_FRACTION) / (1.0f - SWING_FRACTION);
  return {half - 2.0f * half * s, g.standHeight};
}
