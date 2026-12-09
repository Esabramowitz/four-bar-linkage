#include <Arduino.h>

constexpr uint8_t SOLENOID_PIN = A4;
constexpr uint8_t SWITCH_PIN = 8;

void setup() {
  digitalWrite(SOLENOID_PIN, LOW);
  pinMode(SOLENOID_PIN, OUTPUT);
  pinMode(SWITCH_PIN, INPUT);
  digitalWrite(LED_BUILTIN, LOW);
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  const int switchState = digitalRead(SWITCH_PIN);
  digitalWrite(SOLENOID_PIN, switchState);
  digitalWrite(LED_BUILTIN, switchState);
}
