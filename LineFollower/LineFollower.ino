#include "Controller.h"
#include "Tuning.h"

// Select the wiring profile before uploading. Pins go from robot left to right.
#ifndef SENSOR_COUNT
#define SENSOR_COUNT 8
#endif
constexpr uint8_t lineLevel = HIGH;
#if SENSOR_COUNT == 8
constexpr uint8_t sensors[] = {7, 4, 3, 2, 13, 12, 11, 8};
constexpr uint8_t leftPWM = 9, leftForward = A1, leftReverse = A2;
constexpr uint8_t rightPWM = 10, rightForward = A4, rightReverse = A3;
constexpr uint8_t startingSpeed = 80;
#elif SENSOR_COUNT == 5
constexpr uint8_t sensors[] = {2, 3, 7, 4, 5};
constexpr uint8_t leftPWM = 6, leftForward = 12, leftReverse = 13;
constexpr uint8_t rightPWM = 9, rightForward = 10, rightReverse = 11;
constexpr uint8_t startingSpeed = 105;
#else
#error "Choose 5 or 8 sensors"
#endif

lfr::Controller controller;
lfr::Receiver tuning;
lfr::Settings settings = {35.96f, 0.21f, 9.074f, startingSpeed};
uint32_t lastTick, lastFrame, lastConfig;
bool configDue = true;

void wheel(uint8_t pwm, uint8_t forwardPin, uint8_t reversePin, int command) {
  // Disable the old direction before enabling the other input.
  if (command > 0) {
    digitalWrite(reversePin, LOW);
    digitalWrite(forwardPin, HIGH);
  } else {
    digitalWrite(forwardPin, LOW);
    digitalWrite(reversePin, command < 0 ? HIGH : LOW);
  }
  analogWrite(pwm, abs(command));
}

void setup() {
  for (uint8_t pin : sensors) pinMode(pin, INPUT);
  const uint8_t outputs[] = {leftPWM, leftForward, leftReverse, rightPWM, rightForward, rightReverse};
  for (uint8_t pin : outputs) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.begin(9600);
}

void sendFrame(uint8_t mask, const lfr::Output &out) {
  static const char *const names[] = {"WAIT","TRACK","CROSS","GAP","SEARCH","LOST","FINISH","IDLE"};
  Serial.print(out.error, 2); Serial.print(',');
  Serial.print(mask); Serial.print(',');
  Serial.print(out.left); Serial.print(',');
  Serial.print(out.right); Serial.print(',');
  Serial.print(settings.base); Serial.print(',');
  Serial.print(SENSOR_COUNT); Serial.print(',');
  Serial.println(names[out.mode]);
}

void loop() {
  uint32_t now = millis();
  // Never wait for a whole line or a serial timeout in the motor loop.
  for (uint8_t i = 0; i < 12 && Serial.available(); ++i) {
    if (tuning.feed(Serial.read(), now, settings)) {
      controller.resetPid();
      configDue = true;
    }
  }
  if (now - lastTick < lfr::tickMs) return;
  lastTick = now;
  uint8_t mask = 0;
  for (uint8_t pin : sensors)
    mask = (mask << 1) | (digitalRead(pin) == lineLevel);
  lfr::Output out = controller.step(now, mask, SENSOR_COUNT, settings);
  wheel(leftPWM, leftForward, leftReverse, out.left);
  wheel(rightPWM, rightForward, rightReverse, out.right);

  if (now - lastFrame >= 50 && Serial.availableForWrite() >= 40) {
    lastFrame = now;
    sendFrame(mask, out);
  }
  // Periodic readback also synchronizes a dashboard joining mid-run.
  if ((configDue || now - lastConfig >= 1000) && Serial.availableForWrite() >= 36) {
    lastConfig = now;
    configDue = false;
    Serial.print(F("CFG,"));
    Serial.print(settings.kp, 3); Serial.print(',');
    Serial.print(settings.ki, 3); Serial.print(',');
    Serial.print(settings.kd, 3); Serial.print(',');
    Serial.println(settings.base);
  }
}
