#include <Arduino.h>

constexpr uint8_t MOTOR_ENABLE_PIN = 11;  // H-bridge ENA
constexpr uint8_t MOTOR_IN1_PIN = 12;
constexpr uint8_t MOTOR_IN2_PIN = 13;

constexpr unsigned long STEP_MS = 250;

void setup() {
  digitalWrite(MOTOR_ENABLE_PIN, LOW);
  pinMode(MOTOR_ENABLE_PIN, OUTPUT);
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);

  Serial.begin(115200);
}

void loop() {
  Serial.println(F("1: First direction"));
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, HIGH);
  digitalWrite(MOTOR_ENABLE_PIN, HIGH);
  delay(STEP_MS);

  Serial.println(F("2: Hard Brake"));
  digitalWrite(MOTOR_IN2_PIN, LOW);  // Both inputs LOW, ENA stays HIGH.
  delay(STEP_MS);

  Serial.println(F("3: Reverse direction"));
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  delay(STEP_MS);

  Serial.println(F("4: Hard Brake"));
  digitalWrite(MOTOR_IN2_PIN, HIGH);  // Both inputs HIGH, ENA stays HIGH.
  delay(STEP_MS);

  Serial.println(F("5: First Direction"));
  digitalWrite(MOTOR_IN1_PIN, LOW);
  delay(STEP_MS);

  Serial.println(F("6: Soft Brake"));
  digitalWrite(MOTOR_ENABLE_PIN, LOW);  // Disable drive so the motor coasts.
  delay(STEP_MS);
}
