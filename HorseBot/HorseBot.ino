// Walking horse robot
// ESP32-S2 Mini driving 8 servos directly: one hip and one knee per leg.
// Power: 2x 18650 through a 5 V buck converter, with all grounds connected.
//
// Library: ESP32Servo
// Serial commands (115200 baud): w walk, b back, s stand, c center, x servos off
//                                t<leg><h|k><degrees> trim, e.g. tflh-4

#include <ESP32Servo.h>
#include "HorseGait.h"

struct Joint {
  const char* name;
  int pin;
  int direction;  // 1 or -1: flip if the joint moves the wrong way
  float trim;     // degrees added so that 90 is exactly neutral
};

// Default pins: change them to match the wiring.
// Names: f/b = front/back, l/r = left/right, h/k = hip/knee.
Joint hips[LEG_COUNT] = {
  {"flh", 1, 1, 0}, {"frh", 4, -1, 0}, {"blh", 8, 1, 0}, {"brh", 13, -1, 0}};
Joint knees[LEG_COUNT] = {
  {"flk", 2, 1, 0}, {"frk", 6, -1, 0}, {"blk", 10, 1, 0}, {"brk", 14, -1, 0}};

const int NEUTRAL = 90;      // servo angle with the leg straight down
const int SERVO_MIN = 15;
const int SERVO_MAX = 165;
const int PULSE_MIN_US = 500;
const int PULSE_MAX_US = 2500;
const uint32_t FRAME_MS = 20;

Servo hipServos[LEG_COUNT];
Servo kneeServos[LEG_COUNT];
LegAngles current[LEG_COUNT];
GaitSettings gait;

enum Mode { CENTER, STAND, WALK, OFF };
Mode mode = CENTER;
float walkDirection = 1;
float requestedDirection = 1;
float stepAmount = 0;  // 0 = standing, 1 = full steps
float phase = 0;
uint32_t lastFrame = 0;

void writeJoint(Servo& servo, const Joint& joint, float angle) {
  float target = NEUTRAL + joint.direction * angle + joint.trim;
  target = constrain(target, (float)SERVO_MIN, (float)SERVO_MAX);
  float us = PULSE_MIN_US + (PULSE_MAX_US - PULSE_MIN_US) * target / 180.0f;
  servo.writeMicroseconds((int)us);
}

void writeLeg(int leg) {
  writeJoint(hipServos[leg], hips[leg], current[leg].hip);
  writeJoint(kneeServos[leg], knees[leg], current[leg].knee);
}

// Move toward the target, limited to maxStep degrees per frame.
float approach(float value, float target, float maxStep) {
  return value + constrain(target - value, -maxStep, maxStep);
}

void moveLeg(int leg, LegAngles target, float maxStep) {
  current[leg].hip = approach(current[leg].hip, target.hip, maxStep);
  current[leg].knee = approach(current[leg].knee, target.knee, maxStep);
  writeLeg(leg);
}

void attachServos() {
  // Attach one at a time so the servos don't all draw current at once.
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    if (!hipServos[leg].attached()) {
      hipServos[leg].setPeriodHertz(50);
      hipServos[leg].attach(hips[leg].pin, PULSE_MIN_US, PULSE_MAX_US);
    }
    if (!kneeServos[leg].attached()) {
      kneeServos[leg].setPeriodHertz(50);
      kneeServos[leg].attach(knees[leg].pin, PULSE_MIN_US, PULSE_MAX_US);
    }
    writeLeg(leg);
    delay(150);
  }
}

void detachServos() {
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    hipServos[leg].detach();
    kneeServos[leg].detach();
  }
}

void setMode(Mode next) {
  if (mode == OFF && next != OFF) attachServos();
  if (next == OFF) {
    detachServos();
    stepAmount = 0;
  }
  mode = next;
}

void setTrim(const String& text) {  // e.g. "flh-4"
  String name = text.substring(0, 3);
  float value = constrain(text.substring(3).toFloat(), -30.0f, 30.0f);
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    Joint* pair[2] = {&hips[leg], &knees[leg]};
    for (Joint* joint : pair) {
      if (name == joint->name) {
        joint->trim = value;
        Serial.printf("%s trim = %.1f\n", joint->name, value);
        return;
      }
    }
  }
  Serial.println("Unknown joint. Use names like flh or brk.");
}

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  switch (line[0]) {
    case 'w': requestedDirection = 1; setMode(WALK); break;
    case 'b': requestedDirection = -1; setMode(WALK); break;
    case 's': setMode(STAND); break;
    case 'c': setMode(CENTER); break;
    case 'x': setMode(OFF); break;
    case 't': setTrim(line.substring(1)); break;
    default: Serial.println("w walk, b back, s stand, c center, x off, tflh-4 trim");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  attachServos();  // starts centered at 90 degrees
  Serial.println("Horse ready. Send s to stand, then w to walk.");
  lastFrame = millis();
}

void loop() {
  handleSerial();
  uint32_t now = millis();
  if (now - lastFrame < FRAME_MS) return;
  float dt = min((now - lastFrame) / 1000.0f, 0.05f);
  lastFrame = now;
  if (mode == OFF) return;

  // Shrink the steps to zero before stopping or changing direction.
  bool wantsToWalk = mode == WALK && requestedDirection == walkDirection;
  stepAmount = approach(stepAmount, wantsToWalk ? 1.0f : 0.0f, dt / 1.5f);
  if (stepAmount == 0) walkDirection = requestedDirection;
  if (stepAmount > 0) {
    phase += dt / gait.period;
    phase -= floorf(phase);
  }

  for (int leg = 0; leg < LEG_COUNT; leg++) {
    LegAngles target = {0, 0};
    if (mode != CENTER || stepAmount > 0) {
      FootPoint foot = gaitFoot((Leg)leg, phase, gait, walkDirection, stepAmount);
      if (!solveLeg(foot, target)) continue;  // out of reach: hold position
    }
    moveLeg(leg, target, stepAmount > 0 ? 6.0f : 1.5f);
  }
}
