
#include <Arduino.h>

//////////////////////////////////////////////
// STATE MACHINE
//////////////////////////////////////////////

constexpr int CALIBRATE     = 1;
constexpr int FIRST_BUTTON  = 2;
constexpr int SECOND_BUTTON = 3;
constexpr int THIRD_BUTTON  = 4;
constexpr int WAIT          = 5;

int state = CALIBRATE;
int old_state = CALIBRATE;

//////////////////////////////////////////////
// POSITION AND VELOCITY
//////////////////////////////////////////////

constexpr int MIN_VEL_COMP_COUNT = 2;
constexpr unsigned long MIN_VEL_COMP_TIME = 10000;

volatile long motorPosition = 0;
volatile int encoderStatus = 0;

float motorVelocity = 0.0f;

long previousMotorPosition = 0;
unsigned long previousVelCompTime = 0;

//////////////////////////////////////////////
// TARGET POSITIONS
//////////////////////////////////////////////

constexpr long HOME_POSITION          = 0;
constexpr long FIRST_BUTTON_POSITION  = 00;
constexpr long SECOND_BUTTON_POSITION = -825;
constexpr long THIRD_BUTTON_POSITION  = -1340;

constexpr long TARGET_BAND1 = 2;
constexpr long TARGET_BAND2 = 30;
constexpr long TARGET_BAND3 = 0;


constexpr float CALIBRATION_VOLTAGE = 10.0f;

constexpr unsigned long WAIT_TIME = 1000000;
constexpr unsigned long HOMING_TIMEOUT = 1000000000;

unsigned long startWaitTime = 0;
unsigned long startHomingTime = 0;

//////////////////////////////////////////////
// PID CONTROLLER
//////////////////////////////////////////////

struct PIDGains {
    float kp;
    float kd;
    float ki;
};

// Gain order: KP, KD, KI

constexpr PIDGains GAINS_FIRST = {
    0.08f, 0.002f, 0.000f
};

constexpr PIDGains GAINS_SECOND_FROM_HOME = {
    0.08f, 0.0045f, 0.001f
};

constexpr PIDGains GAINS_SECOND_FROM_FAR_END = {
    0.08f, 0.0015f, 0.001f
};

constexpr PIDGains GAINS_THIRD = {
    0.08f, 0.005f, 0.00f
};

/*
constexpr PIDGains GAINS_FIRST = {
    0.0045f, 0.00001f, 0.003f
};

constexpr PIDGains GAINS_SECOND_FROM_HOME = {
    0.004f, 0.00025f, 0.002f
};

constexpr PIDGains GAINS_SECOND_FROM_FAR_END = {
    0.0185f, 0.00025f, 0.017f
};

constexpr PIDGains GAINS_THIRD = {
    0.003f, 0.0f, 0.002f
};
*/


PIDGains activeGains = GAINS_FIRST;

constexpr float SUPPLY_VOLTAGE = 12.0f;
constexpr float BASE_CMD = 1.0f;

constexpr long FRICTION_DEADBAND = 5;

long targetPosition = HOME_POSITION;
long activeBand = TARGET_BAND1;

int activeTarget = 0;

float positionError = 0.0f;
float integralError = 0.0f;
float velocityError = 0.0f;

float desiredVoltage = 0.0f;
float gravityVoltage = 0.0f;
float frictionVoltage = 0.0f;

int motorCommand = 0;

unsigned long executionDuration = 0;
unsigned long lastExecutionTime = 0;

//////////////////////////////////////////////
// GRAVITY COMPENSATION
//////////////////////////////////////////////

constexpr float BALANCE_POSITION = -700.0f;
constexpr float GRAVITY_AT_HOME = -4.0f;
constexpr float GRAVITY_AT_FAR_END = 3.0f;

//////////////////////////////////////////////
// PIN ASSIGNMENTS
//////////////////////////////////////////////

constexpr int PIN_NR_ENCODER_A       = 2;
constexpr int PIN_NR_ENCODER_B       = 3;
constexpr int PIN_NRL_LIMIT_SWITCH   = 8;
constexpr int PIN_NR_PWM_OUTPUT      = 11;
constexpr int PIN_NR_PWM_DIRECTION_1 = 12;
constexpr int PIN_NR_PWM_DIRECTION_2 = 13;
constexpr int PIN_BUTTON_PRESS = A4;

// Solenoid Control

constexpr unsigned long PRESS_DURATION = 150000;
constexpr unsigned long RETRACT_DURATION = 100000;

unsigned long pressStartTime = 0;

bool solenoidActive = false;

// Far end reset
constexpr long FAR_END_RESET_POSITION = THIRD_BUTTON_POSITION;
constexpr long FAR_END_RESET_BAND = 150;

// External command inputs.

constexpr int PIN_FIRST_BUTTON  = A0;
constexpr int PIN_SECOND_BUTTON = A1;
constexpr int PIN_THIRD_BUTTON  = A2;
constexpr int PIN_UNUSED_INPUT  = A3;

//////////////////////////////////////////////
// SERIAL MONITORING
//////////////////////////////////////////////

constexpr unsigned long SERIAL_INTERVAL = 50000;

unsigned long lastSerialTime = 0;

//////////////////////////////////////////////
// FUNCTION DECLARATIONS
//////////////////////////////////////////////

void updateMotorPosition();

void resetMotorPosition(
    long position,
    unsigned long now
);

long readMotorPosition();

void updateMotorVelocity(
    long position,
    unsigned long now
);

int readCommandInputs();

void enterMovement(
    int newState,
    long position
);

void enterWait(unsigned long now);

float computeGravityCompensation(long position);

void computePID(
    long position,
    float dt
);

void sendMotorVoltage(float voltage);

void printStateToSerial();

//////////////////////////////////////////////
// SETUP
//////////////////////////////////////////////

void setup() {

    // Encoder inputs.

    pinMode(PIN_NR_ENCODER_A, INPUT_PULLUP);
    pinMode(PIN_NR_ENCODER_B, INPUT_PULLUP);

    // Limit switch.

    pinMode(PIN_NRL_LIMIT_SWITCH, INPUT);

    // Motor driver outputs.

    pinMode(PIN_NR_PWM_OUTPUT, OUTPUT);
    pinMode(PIN_NR_PWM_DIRECTION_1, OUTPUT);
    pinMode(PIN_NR_PWM_DIRECTION_2, OUTPUT);

    // External command inputs.

    pinMode(PIN_FIRST_BUTTON, INPUT);
    pinMode(PIN_SECOND_BUTTON, INPUT);
    pinMode(PIN_THIRD_BUTTON, INPUT);
    pinMode(PIN_UNUSED_INPUT, INPUT);

    // Ensure motor is initially stopped.

    analogWrite(PIN_NR_PWM_OUTPUT, 0);

    digitalWrite(PIN_NR_PWM_DIRECTION_1, LOW);
    digitalWrite(PIN_NR_PWM_DIRECTION_2, LOW);

    // Initialize encoder status.

    encoderStatus =
        (digitalRead(PIN_NR_ENCODER_A) << 1) |
         digitalRead(PIN_NR_ENCODER_B);
    
    // Initialize solenoid
    pinMode(PIN_BUTTON_PRESS, OUTPUT);
    digitalWrite(PIN_BUTTON_PRESS, LOW);

    attachInterrupt(
        digitalPinToInterrupt(PIN_NR_ENCODER_A),
        updateMotorPosition,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(PIN_NR_ENCODER_B),
        updateMotorPosition,
        CHANGE
    );

    Serial.begin(115200);
    Serial.println("Start Executing Program.");

    unsigned long now = micros();

    lastExecutionTime = now;
    previousVelCompTime = now;
    startHomingTime = now;
}

//////////////////////////////////////////////
// MAIN LOOP
//////////////////////////////////////////////

void loop() {

    unsigned long now = micros();

    executionDuration = now - lastExecutionTime;
    lastExecutionTime = now;

    float dt = executionDuration / 1000000.0f;

    // Prevent abnormally large integration steps.

    if (dt > 0.05f) {
        dt = 0.05f;
    }

    // Read position and update velocity.

    long position = readMotorPosition();

   if (digitalRead(PIN_NRL_LIMIT_SWITCH) == HIGH) {
    resetMotorPosition(HOME_POSITION, now);
    position = HOME_POSITION;
    }

    updateMotorVelocity(position, now);

    // Recalibrate at the far end.
    if (activeTarget == THIRD_BUTTON &&
        abs(position - THIRD_BUTTON_POSITION) <= FAR_END_RESET_BAND &&
        motorVelocity == 0.0f) {

        resetMotorPosition(FAR_END_RESET_POSITION, now);
        position = FAR_END_RESET_POSITION;
    }

    //////////////////////////////////////////
    // INITIAL HOMING
    //////////////////////////////////////////

    if (state == CALIBRATE) {

        if (digitalRead(PIN_NRL_LIMIT_SWITCH) == HIGH) {

            // Stop the motor at the home switch.
            
            sendMotorVoltage(0.0f);

            // Establish the home reference.

            resetMotorPosition(HOME_POSITION, now);

            position = HOME_POSITION;

            targetPosition = HOME_POSITION;
            activeTarget = 0;
            activeGains = GAINS_FIRST;

            integralError = 0.0f;

            positionError = 0.0f;
            velocityError = 0.0f;

            enterWait(now);

            Serial.println("Calibration complete.");
            Serial.println("Ready for input commands.");

            return;
        }

        else if (
            now - startHomingTime >= HOMING_TIMEOUT
        ) {

            sendMotorVoltage(0.0f);

            Serial.println("ERROR: Homing timeout.");

            while (true) {
                delay(100);
            }
        }

        else {

            // Positive voltage moves toward home.

            desiredVoltage = CALIBRATION_VOLTAGE;

            integralError = 0.0f;
            gravityVoltage = 0.0f;
            frictionVoltage = 0.0f;
        }
    }

    //////////////////////////////////////////
    // NORMAL OPERATION
    //////////////////////////////////////////

    else {

        //////////////////////////////////////
        // READ EXTERNAL COMMANDS
        //////////////////////////////////////

        int requestedTarget = readCommandInputs();

        // Change the target only when a different
        // button is requested.
        //
        // This prevents a sustained HIGH signal
        // from continuously resetting the PID.

        if (
            requestedTarget != 0
            && requestedTarget != activeTarget
        ) {

            enterMovement(
                requestedTarget,
                position
            );
        }

        //////////////////////////////////////
        // STATE MACHINE
        //////////////////////////////////////

        switch (state) {

            case FIRST_BUTTON:

            case SECOND_BUTTON:

            case THIRD_BUTTON:

                // Check whether the mechanism has
                // reached the commanded position.

                if (
                    abs(targetPosition - position)
                        <= activeBand
                    && motorVelocity == 0.0f
                ) {

                    enterWait(now);

                    Serial.println("Target reached.");
                }

                break;

            case WAIT:

                // Continue holding the target.
                //
                // A new input command can interrupt
                // this state at any time.

                break;

            default:

                sendMotorVoltage(0.0f);

                Serial.println("ERROR: Invalid state.");

                while (true) {
                    delay(100);
                }
        }

        //////////////////////////////////////
        // POSITION CONTROLLER
        //////////////////////////////////////

        // Brief motor-off period after initial homing.
        // New movement commands can interrupt this.

        if (
            state == WAIT
            && old_state == CALIBRATE
            && now - startWaitTime < WAIT_TIME
        ) {

            desiredVoltage = 0.0f;

            integralError = 0.0f;
            gravityVoltage = 0.0f;
            frictionVoltage = 0.0f;
        }

        else {

            // PID remains active even after reaching
            // the target position.

            computePID(position, dt);
        }
    }
    
    bool atTarget =
        state != CALIBRATE &&
        activeTarget != 0 &&
        abs(position - targetPosition) <= activeBand;

    if (!atTarget) {
        digitalWrite(PIN_BUTTON_PRESS, LOW);
        solenoidActive = false;
    }

    else if (solenoidActive) {
        if (now - pressStartTime >= PRESS_DURATION) {
            digitalWrite(PIN_BUTTON_PRESS, LOW);
            solenoidActive = false;
            pressStartTime = now;
        }
    }

    else if (now - pressStartTime >= RETRACT_DURATION) {
        digitalWrite(PIN_BUTTON_PRESS, HIGH);
        solenoidActive = true;
        pressStartTime = now;
    }
    //////////////////////////////////////////
    // SEND MOTOR COMMAND
    //////////////////////////////////////////

    sendMotorVoltage(desiredVoltage);

    //////////////////////////////////////////
    // SERIAL MONITORING
    //////////////////////////////////////////

    if (now - lastSerialTime >= SERIAL_INTERVAL) {

        lastSerialTime = now;

        printStateToSerial();
    }
}

//////////////////////////////////////////////
// READ EXTERNAL COMMAND INPUTS
//////////////////////////////////////////////

int readCommandInputs() {

    // Priority: A0 > A1 > A2.
    //
    // A3 is intentionally ignored.

    if (digitalRead(PIN_FIRST_BUTTON) == HIGH) {

        return FIRST_BUTTON;
    }

    else if (
        digitalRead(PIN_SECOND_BUTTON) == HIGH
    ) {

        return SECOND_BUTTON;
    }

    else if (
        digitalRead(PIN_THIRD_BUTTON) == HIGH
    ) {

        return THIRD_BUTTON;
    }

    // No new command.

    return 0;
}

//////////////////////////////////////////////
// ENTER NEW MOVEMENT
//////////////////////////////////////////////

void enterMovement(int newState, long position) {

    digitalWrite(PIN_BUTTON_PRESS, LOW);

    solenoidActive = false;

    pressStartTime = micros();

    state = newState;

    activeTarget = newState;

    // Clear accumulated integral error from
    // the previous target.

    integralError = 0.0f;

    switch (newState) {

        case FIRST_BUTTON:

            targetPosition = FIRST_BUTTON_POSITION;
            activeBand = TARGET_BAND1;

            activeGains = GAINS_FIRST;

            break;

        case SECOND_BUTTON:

            targetPosition = SECOND_BUTTON_POSITION;
            activeBand = TARGET_BAND2;

            // Select PID gains based on the initial
            // position relative to the second button.

            if (position >= SECOND_BUTTON_POSITION) {

                activeGains = GAINS_SECOND_FROM_HOME;
            }

            else {

                activeGains =
                    GAINS_SECOND_FROM_FAR_END;

            }

            break;

        case THIRD_BUTTON:

            targetPosition = THIRD_BUTTON_POSITION;
            activeBand = TARGET_BAND3;

            activeGains = GAINS_THIRD;

            break;

        default:

            sendMotorVoltage(0.0f);

            while (true) {
                delay(100);
            }
    }

    // These gains remain selected until a new
    // target is commanded.

    positionError = targetPosition - position;
}

//////////////////////////////////////////////
// ENTER WAIT STATE
//////////////////////////////////////////////

void enterWait(unsigned long now) {

    startWaitTime = now;

    old_state = state;

    state = WAIT;

    // Preserve target position, PID gains,
    // and accumulated integral error.
}

//////////////////////////////////////////////
// GRAVITY COMPENSATION
//////////////////////////////////////////////

float computeGravityCompensation(long position) {

    // Clamp position to calibrated range.

    float x = constrain(
        (float)position,
        (float)THIRD_BUTTON_POSITION,
        (float)HOME_POSITION
    );

    if (x >= BALANCE_POSITION) {

        // -700 counts ->  0 V
        //     0 counts -> -4 V

        return GRAVITY_AT_HOME *
            (x - BALANCE_POSITION) /
            (HOME_POSITION - BALANCE_POSITION);
    }

    else {

        //  -700 counts -> 0 V
        // -1400 counts -> 3 V

        return GRAVITY_AT_FAR_END *
            (BALANCE_POSITION - x) /
            (BALANCE_POSITION - THIRD_BUTTON_POSITION);
    }
}

//////////////////////////////////////////////
// PID CONTROLLER
//////////////////////////////////////////////

void computePID(long position, float dt) {

    positionError = targetPosition - position;

    velocityError = -motorVelocity;

    //////////////////////////////////////////
    // GRAVITY COMPENSATION
    //////////////////////////////////////////

    gravityVoltage =
        computeGravityCompensation(position);

    //////////////////////////////////////////
    // FRICTION COMPENSATION
    //////////////////////////////////////////

    frictionVoltage = 0.0f;

    if (positionError > FRICTION_DEADBAND) {

        frictionVoltage = BASE_CMD;
    }

    else if (
        positionError < -FRICTION_DEADBAND
    ) {

        frictionVoltage = -BASE_CMD;
    }

    //////////////////////////////////////////
    // PROPORTIONAL AND DERIVATIVE TERMS
    //////////////////////////////////////////

    float proportionalTerm =
        activeGains.kp * positionError;

    float derivativeTerm =
        activeGains.kd * velocityError;

    //////////////////////////////////////////
    // INTEGRAL AND ANTI-WINDUP
    //////////////////////////////////////////

    float proposedIntegral =
        integralError + positionError * dt;

    float proposedVoltage =
        proportionalTerm +
        activeGains.ki * proposedIntegral +
        derivativeTerm +
        gravityVoltage +
        frictionVoltage;

    bool positiveSaturation =
        proposedVoltage > SUPPLY_VOLTAGE
        && positionError > 0.0f;

    bool negativeSaturation =
        proposedVoltage < -SUPPLY_VOLTAGE
        && positionError < 0.0f;

    bool blockedByHomeSwitch =
        digitalRead(PIN_NRL_LIMIT_SWITCH) == HIGH
        && proposedVoltage > 0.0f
        && positionError > 0.0f;

    // Only integrate when it will not worsen
    // saturation or push into the home end stop.

    if (
        !positiveSaturation
        && !negativeSaturation
        && !blockedByHomeSwitch
    ) {

        integralError = proposedIntegral;
    }

    //////////////////////////////////////////
    // TOTAL VOLTAGE
    //////////////////////////////////////////

    desiredVoltage =
        proportionalTerm +
        activeGains.ki * integralError +
        derivativeTerm +
        gravityVoltage +
        frictionVoltage;

    desiredVoltage = constrain(
        desiredVoltage,
        -SUPPLY_VOLTAGE,
        SUPPLY_VOLTAGE
    );
}

//////////////////////////////////////////////
// MOTOR VOLTAGE OUTPUT
//////////////////////////////////////////////

void sendMotorVoltage(float voltage) {

    voltage = constrain(
        voltage,
        -SUPPLY_VOLTAGE,
        SUPPLY_VOLTAGE
    );

    // Prevent driving farther into home.

    if (
        digitalRead(PIN_NRL_LIMIT_SWITCH) == HIGH
        && voltage > 0.0f
    ) {

        voltage = 0.0f;
    }

    desiredVoltage = voltage;

    motorCommand = (int)(
        abs(voltage) * 255.0f / SUPPLY_VOLTAGE
    );

    motorCommand = constrain(
        motorCommand,
        0,
        255
    );

    static int previousDirection = 0;

    int direction = 0;

    if (voltage > 0.0f) {

        direction = 1;
    }

    else if (voltage < 0.0f) {

        direction = -1;
    }

    // Disable PWM before changing direction.

    if (direction != previousDirection) {

        analogWrite(PIN_NR_PWM_OUTPUT, 0);

        if (direction > 0) {

            digitalWrite(
                PIN_NR_PWM_DIRECTION_2, LOW
            );

            digitalWrite(
                PIN_NR_PWM_DIRECTION_1, HIGH
            );
        }

        else if (direction < 0) {

            digitalWrite(
                PIN_NR_PWM_DIRECTION_2, HIGH
            );

            digitalWrite(
                PIN_NR_PWM_DIRECTION_1, LOW
            );
        }

        else {

            digitalWrite(
                PIN_NR_PWM_DIRECTION_1, LOW
            );

            digitalWrite(
                PIN_NR_PWM_DIRECTION_2, LOW
            );
        }

        previousDirection = direction;
    }

    analogWrite(
        PIN_NR_PWM_OUTPUT,
        motorCommand
    );
}

//////////////////////////////////////////////
// READ ENCODER POSITION
//////////////////////////////////////////////

long readMotorPosition() {

    noInterrupts();

    long position = motorPosition;

    interrupts();

    return position;
}

//////////////////////////////////////////////
// RESET ENCODER POSITION
//////////////////////////////////////////////

void resetMotorPosition(
    long position,
    unsigned long now
) {

    noInterrupts();

    motorPosition = position;

    interrupts();

    // Reset velocity history to avoid a
    // velocity spike following calibration.

    previousMotorPosition = position;

    previousVelCompTime = now;

    motorVelocity = 0.0f;
}

//////////////////////////////////////////////
// MOTOR VELOCITY
//////////////////////////////////////////////

void updateMotorVelocity(
    long position,
    unsigned long now
) {

    unsigned long elapsedTime =
        now - previousVelCompTime;

    long positionChange =
        position - previousMotorPosition;

    if (
        elapsedTime > 0
        && (
            abs(positionChange) > MIN_VEL_COMP_COUNT
            || elapsedTime >= MIN_VEL_COMP_TIME
        )
    ) {

        motorVelocity =
            (float)positionChange *
            1000000.0f /
            (float)elapsedTime;

        previousMotorPosition = position;

        previousVelCompTime = now;
    }
}

//////////////////////////////////////////////
// ENCODER INTERRUPT
//////////////////////////////////////////////

void updateMotorPosition() {

    encoderStatus <<= 1;

    encoderStatus |= digitalRead(
        PIN_NR_ENCODER_A
    );

    encoderStatus <<= 1;

    encoderStatus |= digitalRead(
        PIN_NR_ENCODER_B
    );

    encoderStatus &= 15;

    if (
        encoderStatus == 2
        || encoderStatus == 4
        || encoderStatus == 11
        || encoderStatus == 13
    ) {

        motorPosition++;
    }

    else if (
        encoderStatus == 1
        || encoderStatus == 7
        || encoderStatus == 8
        || encoderStatus == 14
    ) {

        motorPosition--;
    }
}

//////////////////////////////////////////////
// SERIAL MONITOR
//////////////////////////////////////////////

void printStateToSerial() {

    Serial.print("State#: ");
    Serial.print(state);

    Serial.print("  MP: ");
    Serial.print(readMotorPosition());

    Serial.print("  TP: ");
    Serial.print(targetPosition);
/*
    Serial.print("  MV: ");
    Serial.print(motorVelocity);

    Serial.print("  PE: ");
    Serial.print(positionError);

    Serial.print("  IE: ");
    Serial.print(integralError);
*/
    Serial.print("  GV: ");
    Serial.print(gravityVoltage, 3);

    Serial.print("  DV: ");
    Serial.print(desiredVoltage, 3);

    Serial.print("  A4: ");
    Serial.print(digitalRead(PIN_BUTTON_PRESS));

    Serial.println();
}
