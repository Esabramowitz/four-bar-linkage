#include <Arduino.h>

constexpr uint8_t MOTOR_ENABLE_PIN = 11;  // H-bridge ENA (PWM)
constexpr uint8_t MOTOR_IN1_PIN = 12;
constexpr uint8_t MOTOR_IN2_PIN = 13;

constexpr int MAX_PWM = 255;
constexpr unsigned long PWM_STEP_MS = 10;

void rampMotor() {
  for (int pwm = 0; pwm <= MAX_PWM; ++pwm) {
    analogWrite(MOTOR_ENABLE_PIN, pwm);
    delay(PWM_STEP_MS);
  }

  for (int pwm = MAX_PWM; pwm >= 0; --pwm) {
    analogWrite(MOTOR_ENABLE_PIN, pwm);
    delay(PWM_STEP_MS);
  }
}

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
  rampMotor();

  Serial.println(F("2: Reverse direction"));
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  rampMotor();
}
