
// ==========================================
// RASPBERRY PI ROBOT MOTOR CONTROL
// Arduino Uno + L298N
// ==========================================

// RIGHT MOTOR
const int ENA = 5;
const int IN1 = 8;
const int IN2 = 7;

// LEFT MOTOR
const int ENB = 6;
const int IN3 = 9;
const int IN4 = 10;

const int cleaner = 4;

// Safety watchdog
const unsigned long WATCHDOG_TIMEOUT = 1000;

unsigned long lastCommandTime = 0;

char currentDirection = 'S';

int currentSpeed = 0;

bool cleanerState = true;


// ==========================================
// CLEANER CONTROL
// ==========================================

void setCleaner(bool state) {

  cleanerState = state;

  // Active LOW relay
  digitalWrite(cleaner, state ? LOW : HIGH);

}

void activatecleaner() {

  setCleaner(true);

}


// ==========================================
// MOTOR FUNCTIONS
// ==========================================

void leftForward(int speedValue) {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  analogWrite(ENA, speedValue);
}

void leftBackward(int speedValue) {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  analogWrite(ENA, speedValue);
}

void leftStop() {

  analogWrite(ENA, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
}


void rightForward(int speedValue) {

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENB, speedValue);
}

void rightBackward(int speedValue) {

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENB, speedValue);
}

void rightStop() {

  analogWrite(ENB, 0);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}


// ==========================================
// STOP BOTH MOTORS
// ==========================================

void stopMotors() {

  leftStop();
  rightStop();

  currentDirection = 'S';
  currentSpeed = 0;
}


// ==========================================
// MOTOR CONTROL
// ==========================================

void executeCommand(char direction, int speedValue) {

  speedValue = constrain(speedValue, 0, 255);

  currentDirection = direction;
  currentSpeed = speedValue;

  switch (direction) {

    case 'F':

      leftForward(speedValue);
      rightForward(speedValue);

      break;

    case 'B':

      leftBackward(speedValue);
      rightBackward(speedValue);

      break;

    case 'L':

      leftStop();
      rightForward(speedValue);

      break;

    case 'R':

      leftForward(speedValue);
      rightStop();

      break;

    case 'S':

      stopMotors();

      break;

    default:

      stopMotors();

      break;
  }
}


// ==========================================
// SERIAL COMMAND READER
// Motor:   F 150
// Cleaner: C 1 (ON)
//          C 0 (OFF)
// ==========================================

void readSerialCommand() {

  if (Serial.available() <= 0) {
    return;
  }

  String command = Serial.readStringUntil('\n');

  command.trim();

  if (command.length() == 0) {
    return;
  }

  char direction = command.charAt(0);

  int speedValue = 0;

  if (command.length() > 1) {

    speedValue = command.substring(1).toInt();

  }

  // CLEANER COMMAND
  if (direction == 'C') {

    if (speedValue == 1) {
      setCleaner(true);
    }
    else if (speedValue == 0) {
      setCleaner(false);
    }

    return;
  }

  // EXISTING MOTOR COMMAND VALIDATION

  if (
    direction != 'F' &&
    direction != 'B' &&
    direction != 'L' &&
    direction != 'R' &&
    direction != 'S'
  ) {

    stopMotors();
    return;
  }

  if (direction == 'S') {

    stopMotors();

  } else {

    executeCommand(direction, speedValue);

  }

  lastCommandTime = millis();
}


// ==========================================
// SETUP
// ==========================================

void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(cleaner, OUTPUT);

  activatecleaner();

  stopMotors();

  Serial.begin(115200);

  Serial.setTimeout(50);

  lastCommandTime = millis();

}


// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  readSerialCommand();

  // Stop motors if Raspberry Pi stops
  // sending heartbeat commands.

  if (
    currentDirection != 'S' &&
    millis() - lastCommandTime > WATCHDOG_TIMEOUT
  ) {

    stopMotors();

  }

}
