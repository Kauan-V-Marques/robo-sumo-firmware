#include <Arduino.h>

#include "strategy.h"

namespace {

#if defined(ESP32)
constexpr uint8_t PIN_START = 34, PIN_LINE_L = 32, PIN_LINE_R = 33;
constexpr uint8_t PIN_ENEMY_L = 25, PIN_ENEMY_C = 26, PIN_ENEMY_R = 27;
constexpr uint8_t PIN_PWM_L = 18, PIN_IN1_L = 19, PIN_IN2_L = 21;
constexpr uint8_t PIN_PWM_R = 5, PIN_IN1_R = 22, PIN_IN2_R = 23;
constexpr int LINE_THRESHOLD = 1200;  // 12-bit ADC
#else
constexpr uint8_t PIN_START = 2, PIN_LINE_L = A0, PIN_LINE_R = A1;
constexpr uint8_t PIN_ENEMY_L = 4, PIN_ENEMY_C = 7, PIN_ENEMY_R = 8;
constexpr uint8_t PIN_PWM_L = 5, PIN_IN1_L = 9, PIN_IN2_L = 10;
constexpr uint8_t PIN_PWM_R = 6, PIN_IN1_R = 11, PIN_IN2_R = 12;
constexpr int LINE_THRESHOLD = 300;  // 10-bit ADC
#endif

sumo::Strategy strategy;

// QTR-style reflectance sensor: the white edge reads low, the black ring reads high.
bool onLine(uint8_t pin) { return analogRead(pin) < LINE_THRESHOLD; }

// Digital distance sensors with open-collector output: low = something in range.
bool sees(uint8_t pin) { return digitalRead(pin) == LOW; }

void drive(uint8_t pwm, uint8_t in1, uint8_t in2, int16_t speed) {
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  analogWrite(pwm, constrain(abs(speed), 0, 255));
}

}  // namespace

void setup() {
  // Named arrays: the Uno toolchain has no std::initializer_list for a braced range.
  const uint8_t outputs[] = {PIN_PWM_L, PIN_IN1_L, PIN_IN2_L, PIN_PWM_R, PIN_IN1_R, PIN_IN2_R};
  for (uint8_t pin : outputs) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  pinMode(PIN_START, INPUT);  // needs an external pull-down, so a loose wire means "stop"
  const uint8_t enemies[] = {PIN_ENEMY_L, PIN_ENEMY_C, PIN_ENEMY_R};
  for (uint8_t pin : enemies) pinMode(pin, INPUT_PULLUP);
}

void loop() {
  sumo::Inputs in;
  in.start = digitalRead(PIN_START) == HIGH;
  in.lineLeft = onLine(PIN_LINE_L);
  in.lineRight = onLine(PIN_LINE_R);
  in.enemyLeft = sees(PIN_ENEMY_L);
  in.enemyCenter = sees(PIN_ENEMY_C);
  in.enemyRight = sees(PIN_ENEMY_R);

  const sumo::Motors out = strategy.update(in, millis());
  drive(PIN_PWM_L, PIN_IN1_L, PIN_IN2_L, out.left);
  drive(PIN_PWM_R, PIN_IN1_R, PIN_IN2_R, out.right);
}
