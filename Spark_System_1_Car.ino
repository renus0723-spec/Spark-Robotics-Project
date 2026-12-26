#include <SoftwareSerial.h>

// SPARK SYSTEM 1 - CODE
// Arduino Uno R3 + HC-05
// Two-way Bluetooth communication

// HC-05: Arduino RX = A4, Arduino TX = A5
SoftwareSerial BT(A4, A5);

// MOTOR PINS
const uint8_t MOTOR_IN1_PIN = 5;
const uint8_t MOTOR_IN2_PIN = 4;
const uint8_t MOTOR_IN3_PIN = 7;
const uint8_t MOTOR_IN4_PIN = 6;

// SENSORS
const uint8_t ULTRASONIC_TRIG_PIN = A0;
const uint8_t ULTRASONIC_ECHO_PIN = A1;
const uint8_t IR_EDGE_PIN = 2;

// OUTPUTS
const uint8_t LED1_PIN = 3;
const uint8_t LED2_PIN = 10;
const uint8_t HORN_PIN = 11;

const uint8_t IR_EDGE_LEVEL = HIGH;

// SENSOR SETTINGS
const unsigned int OBSTACLE_DISTANCE_CM = 10;
const unsigned long ULTRASONIC_TIMEOUT_US = 25000UL;
const unsigned long ULTRASONIC_INTERVAL_MS = 60UL;

// TIMINGS
const unsigned long MANUAL_TURN_MS = 3000UL;
const unsigned long BRIEF_STOP_MS = 100UL;
const unsigned long AVOID_REVERSE_MS = 350UL;
const unsigned long AVOID_TURN_RIGHT_MS = 500UL;
const unsigned long EDGE_REVERSE_MS = 400UL;
const unsigned long EDGE_TURN_RIGHT_MS = 500UL;

// STATES
const uint8_t STATE_STOPPED = 0;
const uint8_t STATE_FORWARD = 1;
const uint8_t STATE_BACKWARD = 2;
const uint8_t STATE_MANUAL_LEFT = 3;
const uint8_t STATE_MANUAL_RIGHT = 4;
const uint8_t STATE_AVOID_STOP_1 = 5;
const uint8_t STATE_AVOID_REVERSE = 6;
const uint8_t STATE_AVOID_STOP_2 = 7;
const uint8_t STATE_AVOID_TURN_RIGHT = 8;
const uint8_t STATE_AVOID_STOP_3 = 9;
const uint8_t STATE_EDGE_STOP_1 = 10;
const uint8_t STATE_EDGE_REVERSE = 11;
const uint8_t STATE_EDGE_STOP_2 = 12;
const uint8_t STATE_EDGE_TURN_RIGHT = 13;
const uint8_t STATE_EDGE_STOP_3 = 14;
const uint8_t STATE_STOPPING = 15;

uint8_t currentState = STATE_STOPPED;

bool led1State = false;
bool led2State = false;
bool hornState = false;

unsigned long stateStartMs = 0;
unsigned long lastPingMs = 0;

// MOTOR FUNCTIONS

void stopMotors() {
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  digitalWrite(MOTOR_IN3_PIN, LOW);
  digitalWrite(MOTOR_IN4_PIN, LOW);
}

void moveForward() {
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  digitalWrite(MOTOR_IN3_PIN, LOW);
  digitalWrite(MOTOR_IN4_PIN, HIGH);
}

void moveBackward() {
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, HIGH);
  digitalWrite(MOTOR_IN3_PIN, HIGH);
  digitalWrite(MOTOR_IN4_PIN, LOW);
}

void turnLeft() {
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, HIGH);
  digitalWrite(MOTOR_IN3_PIN, LOW);
  digitalWrite(MOTOR_IN4_PIN, HIGH);
}

void turnRight() {
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  digitalWrite(MOTOR_IN3_PIN, HIGH);
  digitalWrite(MOTOR_IN4_PIN, LOW);
}

// BLUETOOTH STATUS FUNCTION

void sendStatus(const char* message) {
  BT.println(message);
}

// STATE FUNCTION

void enterState(uint8_t nextState, const char* message = nullptr) {
  currentState = nextState;
  stateStartMs = millis();

  if (nextState == STATE_FORWARD) {
    moveForward();
  }
  else if (nextState == STATE_BACKWARD ||
           nextState == STATE_AVOID_REVERSE ||
           nextState == STATE_EDGE_REVERSE) {
    moveBackward();
  }
  else if (nextState == STATE_MANUAL_LEFT) {
    turnLeft();
  }
  else if (nextState == STATE_MANUAL_RIGHT ||
           nextState == STATE_AVOID_TURN_RIGHT ||
           nextState == STATE_EDGE_TURN_RIGHT) {
    turnRight();
  }
  else {
    stopMotors();
  }

  if (message != nullptr) {
    sendStatus(message);
  }
}

// ULTRASONIC SENSOR

unsigned int readUltrasonicCm() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  unsigned long duration = pulseIn(
    ULTRASONIC_ECHO_PIN,
    HIGH,
    ULTRASONIC_TIMEOUT_US
  );

  if (duration == 0) return 999;

  unsigned long cm = duration / 58UL;

  return (cm == 0) ? 1 : (unsigned int)cm;
}

// BLUETOOTH COMMAND HANDLER

void handleBluetoothCommands() {
  while (BT.available() > 0) {
    char cmd = (char)BT.read();

    if (cmd == 'F') {
      enterState(STATE_FORWARD, "Moving forward");
    }

    else if (cmd == 'B') {
      enterState(STATE_BACKWARD, "Moving backward");
    }

    else if (cmd == 'S') {
      enterState(STATE_STOPPING, "Car is stopping");
    }

    else if (cmd == 'L') {
      enterState(
        STATE_MANUAL_LEFT,
        "Moving left for three seconds"
      );
    }

    else if (cmd == 'R') {
      enterState(
        STATE_MANUAL_RIGHT,
        "Moving right for three seconds"
      );
    }

    else if (cmd == 'H') {
      hornState = !hornState;

      digitalWrite(
        HORN_PIN,
        hornState ? HIGH : LOW
      );

      sendStatus(hornState ? "Horn ON" : "Horn OFF");
    }

    else if (cmd == '1') {
      led1State = !led1State;

      digitalWrite(
        LED1_PIN,
        led1State ? HIGH : LOW
      );

      sendStatus(led1State ? "LED1 ON" : "LED1 OFF");
    }

    else if (cmd == '2') {
      led2State = !led2State;

      digitalWrite(
        LED2_PIN,
        led2State ? HIGH : LOW
      );

      sendStatus(led2State ? "LED2 ON" : "LED2 OFF");
    }
  }
}

// SETUP

void setup() {
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  pinMode(MOTOR_IN3_PIN, OUTPUT);
  pinMode(MOTOR_IN4_PIN, OUTPUT);

  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  pinMode(HORN_PIN, OUTPUT);

  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  pinMode(IR_EDGE_PIN, INPUT);

  stopMotors();

  digitalWrite(LED1_PIN, LOW);
  digitalWrite(LED2_PIN, LOW);
  digitalWrite(HORN_PIN, LOW);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  // HC-05 Bluetooth communication
  BT.begin(9600);

  enterState(STATE_STOPPED);
}

// MAIN LOOP

void loop() {
  handleBluetoothCommands();

  unsigned long now = millis();

  // STOP COMMAND
  if (currentState == STATE_STOPPING) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_STOPPED, "Stopped");
    }
  }

  // FORWARD + EDGE + OBSTACLE DETECTION
  else if (currentState == STATE_FORWARD) {

    if (digitalRead(IR_EDGE_PIN) == IR_EDGE_LEVEL) {
      sendStatus("Edge detected");
      enterState(STATE_EDGE_STOP_1);
      return;
    }

    if (now - lastPingMs >= ULTRASONIC_INTERVAL_MS) {
      lastPingMs = now;

      if (readUltrasonicCm() <= OBSTACLE_DISTANCE_CM) {
        sendStatus("Obstacle detected");
        enterState(STATE_AVOID_STOP_1);
      }
    }
  }

  // MANUAL LEFT AND RIGHT
  else if (
    currentState == STATE_MANUAL_LEFT ||
    currentState == STATE_MANUAL_RIGHT
  ) {
    if (now - stateStartMs >= MANUAL_TURN_MS) {
      enterState(STATE_STOPPED, "Stopped");
    }
  }

  // OBSTACLE AVOIDANCE

  else if (currentState == STATE_AVOID_STOP_1) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_AVOID_REVERSE, "Moving backward");
    }
  }

  else if (currentState == STATE_AVOID_REVERSE) {
    if (now - stateStartMs >= AVOID_REVERSE_MS) {
      enterState(STATE_AVOID_STOP_2);
    }
  }

  else if (currentState == STATE_AVOID_STOP_2) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_AVOID_TURN_RIGHT, "Turning right");
    }
  }

  else if (currentState == STATE_AVOID_TURN_RIGHT) {
    if (now - stateStartMs >= AVOID_TURN_RIGHT_MS) {
      enterState(STATE_AVOID_STOP_3);
    }
  }

  else if (currentState == STATE_AVOID_STOP_3) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_FORWARD, "Moving forward");
    }
  }

  // EDGE AVOIDANCE

  else if (currentState == STATE_EDGE_STOP_1) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_EDGE_REVERSE, "Moving backward");
    }
  }

  else if (currentState == STATE_EDGE_REVERSE) {
    if (now - stateStartMs >= EDGE_REVERSE_MS) {
      enterState(STATE_EDGE_STOP_2);
    }
  }

  else if (currentState == STATE_EDGE_STOP_2) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_EDGE_TURN_RIGHT, "Turning right");
    }
  }

  else if (currentState == STATE_EDGE_TURN_RIGHT) {
    if (now - stateStartMs >= EDGE_TURN_RIGHT_MS) {
      enterState(STATE_EDGE_STOP_3);
    }
  }

  else if (currentState == STATE_EDGE_STOP_3) {
    if (now - stateStartMs >= BRIEF_STOP_MS) {
      enterState(STATE_FORWARD, "Moving forward");
    }
  }
}

// END OF SPARK SYSTEM 1 SKETCH
