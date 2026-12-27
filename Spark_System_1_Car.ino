
/*
 * SPARK SYSTEM 1 - FINAL CORRECTED FIRMWARE
 * Arduino Uno R3 + HC-05 + SG90
 * Non-blocking state machine
 */

#include <SoftwareSerial.h>
#include <Servo.h>
#include <ctype.h>

// ================ PIN DEFINITIONS ================

// Bluetooth
const uint8_t BT_RX_PIN = A4;
const uint8_t BT_TX_PIN = A5;

// Motor driver
const uint8_t IN1_PIN = 5;
const uint8_t IN2_PIN = 4;
const uint8_t IN3_PIN = 7;
const uint8_t IN4_PIN = 6;

// Sensors
const uint8_t TRIG_PIN = A0;
const uint8_t ECHO_PIN = A1;
const uint8_t IR_PIN = 2;

// Outputs
const uint8_t LED1_PIN = 3;
const uint8_t LED2_PIN = 10;
const uint8_t HORN_PIN = 11;
const uint8_t SERVO_PIN = 9;

// ================ SETTINGS ================

const uint8_t IR_EDGE_LEVEL = HIGH;

const unsigned int OBSTACLE_DISTANCE_CM = 10;

const unsigned long ULTRASONIC_INTERVAL_MS = 60;
const unsigned long ULTRASONIC_TIMEOUT_US = 25000UL;

const unsigned long MANUAL_TURN_MS = 3000UL;

const unsigned long BRIEF_STOP_MS = 100UL;

const unsigned long OBS_REVERSE_MS = 350UL;
const unsigned long OBS_TURN_RIGHT_MS = 530UL;

const unsigned long EDGE_REVERSE_MS = 400UL;
const unsigned long EDGE_TURN_RIGHT_MS = 530UL;

const unsigned long SERVO_INTERVAL_MS = 1000UL;

const int SERVO_ANGLE_LOW = 0;
const int SERVO_ANGLE_HIGH = 70;

// ================ OBJECTS ================

SoftwareSerial BT(BT_RX_PIN, BT_TX_PIN);
Servo scanServo;

// ================ CAR STATES ================

enum CarState {
  STATE_STOPPED,
  STATE_FORWARD,
  STATE_BACKWARD,
  STATE_LEFT_TIMED,
  STATE_RIGHT_TIMED,

  STATE_OBS_STOP_1,
  STATE_OBS_REVERSE,
  STATE_OBS_STOP_2,
  STATE_OBS_TURN_RIGHT,
  STATE_OBS_STOP_3,

  STATE_EDGE_STOP_1,
  STATE_EDGE_REVERSE,
  STATE_EDGE_STOP_2,
  STATE_EDGE_TURN_RIGHT,
  STATE_EDGE_STOP_3
};

CarState carState = STATE_STOPPED;

unsigned long stateStartTime = 0;
unsigned long lastUltrasonicCheck = 0;

bool ultrasonicCheckNow = false;

// Servo
bool servoRunning = false;
int servoAngle = SERVO_ANGLE_LOW;
unsigned long lastServoMoveTime = 0;

// Output states
bool led1State = false;
bool led2State = false;
bool hornState = false;

// ================ MOTOR FUNCTIONS ================

void setMotors(uint8_t a, uint8_t b,
               uint8_t c, uint8_t d) {

  digitalWrite(IN1_PIN, a);
  digitalWrite(IN2_PIN, b);
  digitalWrite(IN3_PIN, c);
  digitalWrite(IN4_PIN, d);
}

void motorsForward() {
  setMotors(HIGH, LOW, LOW, HIGH);
}

void motorsBackward() {
  setMotors(LOW, HIGH, HIGH, LOW);
}

void motorsLeft() {
  setMotors(HIGH, LOW, HIGH, LOW);
}

void motorsRight() {
  setMotors(LOW, HIGH, LOW, HIGH);
}

void motorsStop() {
  setMotors(LOW, LOW, LOW, LOW);
}

// ================ STATE CONTROL ================

void enterState(CarState newState, unsigned long now) {

  carState = newState;
  stateStartTime = now;

  switch (newState) {

    case STATE_FORWARD:
      motorsForward();
      break;

    case STATE_BACKWARD:
    case STATE_OBS_REVERSE:
    case STATE_EDGE_REVERSE:
      motorsBackward();
      break;

    case STATE_LEFT_TIMED:
      motorsLeft();
      break;

    case STATE_RIGHT_TIMED:
    case STATE_OBS_TURN_RIGHT:
    case STATE_EDGE_TURN_RIGHT:
      motorsRight();
      break;

    default:
      motorsStop();
      break;
  }
}

void stopCarImmediate(unsigned long now) {

  motorsStop();
  enterState(STATE_STOPPED, now);

  BT.println(F("Car is stopping"));
  BT.println(F("Stopped"));
}

void startForward(unsigned long now) {

  enterState(STATE_FORWARD, now);

  ultrasonicCheckNow = true;

  BT.println(F("Moving forward"));
}

void resumeForward(unsigned long now) {

  enterState(STATE_FORWARD, now);

  ultrasonicCheckNow = true;

  BT.println(F("Moving forward"));
}

// ================ ULTRASONIC SENSOR ================

long readUltrasonicDistanceCm() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(
    ECHO_PIN,
    HIGH,
    ULTRASONIC_TIMEOUT_US
  );

  if (duration == 0) {
    return -1;
  }

  return (long)(duration / 58UL);
}

// ================ SERVO CONTROL ================

void toggleServo(unsigned long now) {

  if (!servoRunning) {

    servoRunning = true;

    servoAngle = SERVO_ANGLE_LOW;

    scanServo.attach(SERVO_PIN);
    scanServo.write(servoAngle);

    lastServoMoveTime = now;

    BT.println(F("Servo ON"));
  }

  else {

    servoRunning = false;

    if (scanServo.attached()) {
      scanServo.detach();
    }

    BT.println(F("Servo OFF"));
  }
}

void updateServo(unsigned long now) {

  if (!servoRunning) {
    return;
  }

  if (now - lastServoMoveTime >= SERVO_INTERVAL_MS) {

    lastServoMoveTime = now;

    if (servoAngle == SERVO_ANGLE_LOW) {
      servoAngle = SERVO_ANGLE_HIGH;
    }
    else {
      servoAngle = SERVO_ANGLE_LOW;
    }

    scanServo.write(servoAngle);
  }
}

// ================ BLUETOOTH COMMANDS ================

void handleBluetoothCommand(char rawCmd,
                            unsigned long now) {

  if (rawCmd == '\r' || rawCmd == '\n' ||
      rawCmd == ' ' || rawCmd == '\t') {
    return;
  }

  char cmd = (char)toupper((unsigned char)rawCmd);

  switch (cmd) {

    case 'F':
      startForward(now);
      break;

    case 'B':

      enterState(STATE_BACKWARD, now);

      BT.println(F("Moving backward"));
      break;

    case 'S':

      stopCarImmediate(now);
      break;

    case 'L':

      enterState(STATE_LEFT_TIMED, now);

      BT.println(F("Moving left"));
      break;

    case 'R':

      enterState(STATE_RIGHT_TIMED, now);

      BT.println(F("Moving right"));
      break;

    case 'I':

      toggleServo(now);
      break;

    case 'H':

      hornState = !hornState;

      digitalWrite(
        HORN_PIN,
        hornState ? HIGH : LOW
      );

      BT.println(
        hornState ? F("Horn ON") : F("Horn OFF")
      );
      break;

    case '1':

      led1State = !led1State;

      digitalWrite(
        LED1_PIN,
        led1State ? HIGH : LOW
      );

      BT.println(
        led1State ? F("LED1 ON") : F("LED1 OFF")
      );
      break;

    case '2':

      led2State = !led2State;

      digitalWrite(
        LED2_PIN,
        led2State ? HIGH : LOW
      );

      BT.println(
        led2State ? F("LED2 ON") : F("LED2 OFF")
      );
      break;

    default:
      break;
  }
}

void handleBluetooth(unsigned long now) {

  while (BT.available() > 0) {

    char cmd = (char)BT.read();

    handleBluetoothCommand(cmd, millis());
  }
}

// ================ AVOIDANCE SEQUENCES ================

void updateAvoidance(unsigned long now) {

  switch (carState) {

    // ULTRASONIC AVOIDANCE

    case STATE_OBS_STOP_1:

      if (now - stateStartTime >= BRIEF_STOP_MS) {

        enterState(STATE_OBS_REVERSE, now);
        BT.println(F("Moving backward"));
      }
      break;

    case STATE_OBS_REVERSE:

      if (now - stateStartTime >= OBS_REVERSE_MS) {

        enterState(STATE_OBS_STOP_2, now);
      }
      break;

    case STATE_OBS_STOP_2:

      if (now - stateStartTime >= BRIEF_STOP_MS) {

        enterState(STATE_OBS_TURN_RIGHT, now);
        BT.println(F("Turning right"));
      }
      break;

    case STATE_OBS_TURN_RIGHT:

      if (now - stateStartTime >= OBS_TURN_RIGHT_MS) {

        enterState(STATE_OBS_STOP_3, now);
      }
      break;

    case STATE_OBS_STOP_3:

      if (now - stateStartTime >= BRIEF_STOP_MS) {

        resumeForward(now);
      }
      break;

    // IR EDGE AVOIDANCE

    case STATE_EDGE_STOP_1:

      if (now - stateStartTime >= BRIEF_STOP_MS) {

        enterState(STATE_EDGE_REVERSE, now);
        BT.println(F("Moving backward"));
      }
      break;

    case STATE_EDGE_REVERSE:

      if (now - stateStartTime >= EDGE_REVERSE_MS) {

        enterState(STATE_EDGE_STOP_2, now);
      }
      break;

    case STATE_EDGE_STOP_2:

      if (now - stateStartTime >= BRIEF_STOP_MS) {

        enterState(STATE_EDGE_TURN_RIGHT, now);
        BT.println(F("Turning right"));
      }
      break;

    case STATE_EDGE_TURN_RIGHT:

      if (now - stateStartTime >= EDGE_TURN_RIGHT_MS) {

        enterState(STATE_EDGE_STOP_3, now);
      }
      break;

    case STATE_EDGE_STOP_3:

      if (now - stateStartTime >= BRIEF_STOP_MS) {

        resumeForward(now);
      }
      break;

    default:
      break;
  }
}

// ================ SENSOR MONITORING ================

void monitorSensors(unsigned long now) {

  if (carState != STATE_FORWARD) {
    return;
  }

  // IR EDGE DETECTION HAS PRIORITY

  if (digitalRead(IR_PIN) == IR_EDGE_LEVEL) {

    BT.println(F("Edge detected"));

    enterState(STATE_EDGE_STOP_1, now);

    return;
  }

  // ULTRASONIC DETECTION

  if (ultrasonicCheckNow ||
      now - lastUltrasonicCheck >= ULTRASONIC_INTERVAL_MS) {

    ultrasonicCheckNow = false;
    lastUltrasonicCheck = now;

    long distance = readUltrasonicDistanceCm();

    // Ignore invalid echo readings
    if (distance > 0 &&
        distance <= OBSTACLE_DISTANCE_CM) {

      BT.println(F("Obstacle detected"));

      enterState(STATE_OBS_STOP_1, millis());

      return;
    }
  }
}

// ================ SETUP ================

void setup() {

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(IR_PIN, INPUT);

  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  pinMode(HORN_PIN, OUTPUT);

  digitalWrite(TRIG_PIN, LOW);

  digitalWrite(LED1_PIN, LOW);
  digitalWrite(LED2_PIN, LOW);
  digitalWrite(HORN_PIN, LOW);

  motorsStop();

  BT.begin(9600);

  enterState(STATE_STOPPED, millis());

  BT.println(F("SPARK SYSTEM 1 READY"));
}

// ================ MAIN LOOP ================

void loop() {

  unsigned long now = millis();

  // 1. Bluetooth commands always checked first
  handleBluetooth(now);

  now = millis();

  // 2. Independent servo operation
  updateServo(now);

  // 3. Timed manual turns
  if (carState == STATE_LEFT_TIMED ||
      carState == STATE_RIGHT_TIMED) {

    if (now - stateStartTime >= MANUAL_TURN_MS) {

      enterState(STATE_STOPPED, now);

      BT.println(F("Stopped"));
    }
  }

  // 4. Obstacle and edge avoidance sequences
  updateAvoidance(now);

  // 5. Check sensors only while moving forward
  monitorSensors(millis());
}

// ================ END OF SPARK SYSTEM 1 ================
