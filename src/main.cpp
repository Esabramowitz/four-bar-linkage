#include <Arduino.h>
#include <util/atomic.h>

// Machine Design State Machine
// Based off of the state machine developed in the
// University of Michigan ME350 Course
// Edited by Dr. Yesilevskiy with permission of instructors

enum State : uint8_t {
  CALIBRATE = 1,
  FIRST_BUTTON = 2,
  SECOND_BUTTON = 3,
  THIRD_BUTTON = 4,
  WAIT = 5
};

constexpr uint8_t ENCODER_A = 2;
constexpr uint8_t ENCODER_B = 3;
constexpr uint8_t HOME_SWITCH = 8;
constexpr uint8_t MOTOR_ENABLE = 11;
constexpr uint8_t MOTOR_IN1 = 12;
constexpr uint8_t MOTOR_IN2 = 13;
constexpr uint8_t SOLENOID = A4;

constexpr long HOME_POSITION = 0;
constexpr long FIRST_BUTTON_POSITION = 0;
constexpr long SECOND_BUTTON_POSITION = -850;
constexpr long THIRD_BUTTON_POSITION = -1400;
constexpr long TARGET_BAND = 15;
constexpr long FAR_END_MIN_POSITION = THIRD_BUTTON_POSITION + 100;
constexpr long FAR_END_ALIGNED_POSITION = -1360;

constexpr unsigned long FAR_END_STALL_MS = 500;
constexpr unsigned long SELECTOR_DEBOUNCE_MS = 25;
constexpr unsigned long VELOCITY_SAMPLE_US = 10000;
constexpr unsigned long PRESS_MS = 150;
constexpr unsigned long COOLDOWN_MS = 10;
constexpr unsigned long TELEMETRY_MS = 20;

constexpr float SUPPLY_VOLTAGE = 12.0f;
constexpr float HOMING_VOLTAGE = 8.0f;
constexpr float FRICTION_VOLTAGE = 0.0f;
constexpr float BALANCE_POSITION = -700.0f;
constexpr float GRAVITY_AT_HOME = -4.0f;
constexpr float GRAVITY_AT_FAR_END = 3.0f;

struct Gains {
  float kp;
  float kd;
  float ki;
};

// Gain order: KP, KD, KI
constexpr Gains GAINS_FIRST = {
  0.0045f, 0.0001f, 0.003f
};

constexpr Gains GAINS_SECOND_FROM_HOME = {
  0.0065f, 0.0002f, 0.0007f
};

constexpr Gains GAINS_SECOND_FROM_FAR_END = {
  0.016f, 0.00025f, 0.015f
};

constexpr Gains GAINS_THIRD = {
  0.003f, 0.0f, 0.002f
};

struct ButtonInput {
  uint8_t pin;
  State buttonState;
  long target;
  Gains gains;
  bool reading;
  bool active;
  unsigned long changedAt;
};

// If several field lines are active, use this order.
ButtonInput buttons[] = {
  {
    A0, FIRST_BUTTON, FIRST_BUTTON_POSITION,
    GAINS_FIRST, false, false, 0
  },
  {
    A1, SECOND_BUTTON, SECOND_BUTTON_POSITION,
    GAINS_SECOND_FROM_HOME, false, false, 0
  },
  {
    A2, THIRD_BUTTON, THIRD_BUTTON_POSITION,
    GAINS_THIRD, false, false, 0
  }
};

State state = CALIBRATE;
const ButtonInput* selectedButton = nullptr;
Gains activeGains = {};

unsigned long selectionStartedAt;
bool farEndCalibratedForMove = false;

volatile long encoderCount = 0;
uint8_t encoderPhase;
long encoderCorrection = 0;
long lastRawPosition = 0;
unsigned long lastMotionAt;

long velocityReference = 0;
unsigned long velocitySampleAt;
float motorVelocity = 0;
bool homeWasPressed = false;

float integralError = 0;
float driveVoltage = 0;
int appliedPwm = 0;
unsigned long pidUpdatedAt;

bool pressing = false;
bool pressCompleted = false;
bool coolingDown = false;
unsigned long solenoidChangedAt;
unsigned long telemetryAt;


// =====================================================
// ENCODER
// =====================================================

void updateEncoder() {
  static const int8_t step[] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
  };

  const uint8_t phase =
      (digitalRead(ENCODER_A) << 1) |
      digitalRead(ENCODER_B);

  if (digitalRead(HOME_SWITCH) == LOW) {
    encoderCount += step[(encoderPhase << 2) | phase];
  }

  encoderPhase = phase;
}


long sampleEncoder(bool homePressed,
                   unsigned long nowMs,
                   unsigned long nowUs) {
  long rawPosition;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (homePressed) {
      encoderCount = HOME_POSITION;
    }

    rawPosition = encoderCount;
  }

  if (rawPosition != lastRawPosition) {
    lastRawPosition = rawPosition;
    lastMotionAt = nowMs;
  }

  if (homePressed) {
    encoderCorrection = 0;
    motorVelocity = 0;
    velocityReference = rawPosition;
    velocitySampleAt = nowUs;

    if (!homeWasPressed) {
      integralError = 0;
    }

  } else if (nowUs - velocitySampleAt >= VELOCITY_SAMPLE_US) {

    motorVelocity =
        (rawPosition - velocityReference) * 1000000.0f /
        (nowUs - velocitySampleAt);

    velocityReference = rawPosition;
    velocitySampleAt = nowUs;
  }

  homeWasPressed = homePressed;

  return rawPosition;
}


// =====================================================
// FIELD INPUTS
// =====================================================

const ButtonInput* readField(unsigned long now) {
  const ButtonInput* request = nullptr;

  for (auto& button : buttons) {
    const bool reading = digitalRead(button.pin) == HIGH;

    if (reading != button.reading) {
      button.reading = reading;
      button.changedAt = now;
    }

    if (now - button.changedAt >= SELECTOR_DEBOUNCE_MS) {
      button.active = button.reading;
    }

    if (!request && button.active) {
      request = &button;
    }
  }

  return request;
}


// =====================================================
// MOTOR CONTROL
// =====================================================

void setMotorVoltage(float volts) {
  driveVoltage = constrain(
      volts, -SUPPLY_VOLTAGE, SUPPLY_VOLTAGE
  );

  const int pwm = static_cast<int>(
      driveVoltage * 255.0f / SUPPLY_VOLTAGE
  );

  if (pwm == appliedPwm) {
    return;
  }

  if (pwm == 0) {
    analogWrite(MOTOR_ENABLE, 0);

  } else {

    if (appliedPwm == 0 ||
        (pwm > 0) != (appliedPwm > 0)) {

      analogWrite(MOTOR_ENABLE, 0);

      digitalWrite(MOTOR_IN1, pwm > 0 ? HIGH : LOW);
      digitalWrite(MOTOR_IN2, pwm > 0 ? LOW : HIGH);
    }

    analogWrite(MOTOR_ENABLE, abs(pwm));
  }

  appliedPwm = pwm;
}


// =====================================================
// SOLENOID CONTROL
// =====================================================

void retractSolenoid(unsigned long now) {
  if (pressing) {
    digitalWrite(SOLENOID, LOW);

    pressing = false;
    coolingDown = true;
    solenoidChangedAt = now;
  }
}


void updatePress(bool aligned, unsigned long now) {

  if (pressing) {
    if (now - solenoidChangedAt >= PRESS_MS) {
      retractSolenoid(now);
      pressCompleted = true;

      Serial.println(F("Press completed."));
    }

    return;
  }

  if (coolingDown &&
      now - solenoidChangedAt >= COOLDOWN_MS) {
    coolingDown = false;
  }

  // Do not initiate another press after completion.
  if (aligned && !coolingDown && !pressCompleted) {
    digitalWrite(SOLENOID, HIGH);

    pressing = true;
    solenoidChangedAt = now;

    Serial.println(F("Solenoid extended."));
  }
}


// =====================================================
// STATE TRANSITIONS
// =====================================================

void enterWait(unsigned long now) {
  setMotorVoltage(0.0f);
  retractSolenoid(now);
  integralError = 0.0f;
  state = WAIT;
}


void selectButton(const ButtonInput* request,
                  long position,
                  unsigned long nowMs,
                  unsigned long nowUs) {

  retractSolenoid(nowMs);

  selectedButton = request;
  pressCompleted = false;
  farEndCalibratedForMove = false;
  integralError = 0.0f;

  selectionStartedAt = nowMs;
  pidUpdatedAt = nowUs;

  if (!request) {
    enterWait(nowMs);
    return;
  }

  state = request->buttonState;

  activeGains =
      state == SECOND_BUTTON && position < request->target
      ? GAINS_SECOND_FROM_FAR_END
      : request->gains;
}


// =====================================================
// GRAVITY COMPENSATION
// =====================================================

float gravityVoltage(long position) {
  float volts = 0.0f;

  if (BALANCE_POSITION != HOME_POSITION) {

    const float fraction =
        (position - BALANCE_POSITION) /
        (HOME_POSITION - BALANCE_POSITION);

    volts += constrain(fraction, 0.0f, 1.0f) *
             GRAVITY_AT_HOME;
  }

  if (BALANCE_POSITION != THIRD_BUTTON_POSITION) {

    const float fraction =
        (position - BALANCE_POSITION) /
        (THIRD_BUTTON_POSITION - BALANCE_POSITION);

    volts += constrain(fraction, 0.0f, 1.0f) *
             GRAVITY_AT_FAR_END;
  }

  return volts;
}


// =====================================================
// PID CONTROLLER
// =====================================================

void driveToTarget(long position,
                   bool homePressed,
                   unsigned long nowUs) {

  const float seconds =
      (nowUs - pidUpdatedAt) / 1000000.0f;

  pidUpdatedAt = nowUs;

  const float error =
      selectedButton->target - position;

  const float friction =
      error > 5 ? FRICTION_VOLTAGE :
      error < -5 ? -FRICTION_VOLTAGE : 0.0f;

  const float base =
      activeGains.kp * error -
      activeGains.kd * motorVelocity +
      friction +
      gravityVoltage(position);

  const float nextIntegral =
      integralError + error * seconds;

  const float nextVoltage =
      base + activeGains.ki * nextIntegral;

  // Integral anti-windup.
  if (activeGains.ki != 0.0f &&
      !(nextVoltage > SUPPLY_VOLTAGE && error > 0.0f) &&
      !(nextVoltage < -SUPPLY_VOLTAGE && error < 0.0f) &&
      !(homePressed && nextVoltage > 0.0f && error > 0.0f)) {

    integralError = nextIntegral;
  }

  const float voltage =
      base + activeGains.ki * integralError;

  setMotorVoltage(
      homePressed && voltage > 0.0f ? 0.0f : voltage
  );
}


// =====================================================
// BUTTON POSITIONING AND FAR-END RECALIBRATION
// =====================================================

void runButton(long rawPosition,
               bool homePressed,
               unsigned long nowMs,
               unsigned long nowUs) {

  long position = rawPosition + encoderCorrection;

  const bool stationary =
      motorVelocity == 0.0f &&
      nowMs - lastMotionAt >= VELOCITY_SAMPLE_US / 1000;

  // Detect a stall near the far mechanical endpoint.
  if (state == THIRD_BUTTON &&
      !farEndCalibratedForMove &&
      !pressing &&
      !pressCompleted &&
      position <= FAR_END_MIN_POSITION &&
      nowMs - lastMotionAt >= FAR_END_STALL_MS &&
      nowMs - selectionStartedAt >= FAR_END_STALL_MS) {

    // Verify that the stall occurred near the expected
    // physical endpoint.
    if (labs(rawPosition - FAR_END_ALIGNED_POSITION) >
        TARGET_BAND) {

      enterWait(nowMs);

      Serial.print(F("Far-end stall outside alignment band. Raw: "));
      Serial.println(rawPosition);

      return;
    }

    // Recalibrate the corrected encoder position.
    encoderCorrection = THIRD_BUTTON_POSITION - rawPosition;
    position = THIRD_BUTTON_POSITION;

    integralError = 0.0f;
    farEndCalibratedForMove = true;
    pidUpdatedAt = nowUs;

    Serial.println(F("Far-end position recalibrated."));
  }

  // Always use the corrected position for alignment.
  const long error = selectedButton->target - position;
  const bool withinBand = labs(error) <= TARGET_BAND;

  // Finish after one successful press.
  if (pressCompleted) {
    enterWait(nowMs);
    return;
  }

  // If alignment is lost while pressing, retract
  // before attempting to reposition.
  if (pressing && !withinBand) {
    retractSolenoid(nowMs);
    setMotorVoltage(0.0f);

    Serial.println(F("Alignment lost. Retrying press."));

    return;
  }

  // Allow the solenoid to retract before repositioning.
  if (coolingDown) {
    if (nowMs - solenoidChangedAt < COOLDOWN_MS) {
      setMotorVoltage(0.0f);
      pidUpdatedAt = nowUs;
      return;
    }

    coolingDown = false;
  }

  // Keep PID active even after far-end recalibration.
  driveToTarget(position, homePressed, nowUs);

  // Press once the mechanism is stationary and aligned.
  updatePress(stationary && withinBand, nowMs);

  if (pressCompleted) {
    enterWait(nowMs);
  }
}


// =====================================================
// TELEMETRY
// =====================================================

void printTelemetry(long position, unsigned long now) {

  if (now - telemetryAt < TELEMETRY_MS ||
      Serial.availableForWrite() < 52) {
    return;
  }

  telemetryAt = now;

  Serial.print(F("State#: "));
  Serial.print(static_cast<uint8_t>(state));

  Serial.print(F("  MP: "));
  Serial.print(position);

  Serial.print(F("  DV: "));
  Serial.print(driveVoltage);

  Serial.print(F("  PE: "));
  Serial.print(
      selectedButton ? selectedButton->target - position : 0
  );

  Serial.print(F("  IE: "));
  Serial.print(integralError);

  Serial.print(F("  VE: "));
  Serial.println(-motorVelocity);
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  digitalWrite(MOTOR_ENABLE, LOW);
  digitalWrite(SOLENOID, LOW);

  pinMode(MOTOR_ENABLE, OUTPUT);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(SOLENOID, OUTPUT);

  pinMode(HOME_SWITCH, INPUT);
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);

  for (const auto& button : buttons) {
    pinMode(button.pin, INPUT);
  }

  encoderPhase =
      (digitalRead(ENCODER_A) << 1) |
      digitalRead(ENCODER_B);

  attachInterrupt(
      digitalPinToInterrupt(ENCODER_A),
      updateEncoder,
      CHANGE
  );

  attachInterrupt(
      digitalPinToInterrupt(ENCODER_B),
      updateEncoder,
      CHANGE
  );

  velocitySampleAt = micros();
  lastMotionAt = millis();

  Serial.begin(115200);
  Serial.println(F("Start Executing Program."));
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  const unsigned long nowMs = millis();
  const unsigned long nowUs = micros();

  const bool homePressed =
      digitalRead(HOME_SWITCH) == HIGH;

  const long rawPosition =
      sampleEncoder(homePressed, nowMs, nowUs);

  const ButtonInput* request = readField(nowMs);

  if (state != CALIBRATE &&
      request != selectedButton) {

    selectButton(
        request,
        rawPosition + encoderCorrection,
        nowMs,
        nowUs
    );
  }

  switch (state) {

    case CALIBRATE:
      if (homePressed) {
        enterWait(nowMs);
      } else {
        setMotorVoltage(HOMING_VOLTAGE);
      }
      break;

    case FIRST_BUTTON:
    case SECOND_BUTTON:
    case THIRD_BUTTON:
      runButton(rawPosition, homePressed, nowMs, nowUs);
      break;

    case WAIT:
      break;
  }

  printTelemetry(
      rawPosition + encoderCorrection,
      nowMs
  );
}