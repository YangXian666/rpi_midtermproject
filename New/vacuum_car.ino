// ==========================================
// RASPBERRY PI ROBOT MOTOR CONTROL
// Arduino Uno + L298N + 吸塵器繼電器
//
// 非阻塞版本：
//   - 序列埠一個字元一個字元讀進固定大小的緩衝區，
//     不使用 String 和 readStringUntil()，loop() 不會被卡住
//   - 回覆前先檢查傳送緩衝區有沒有空間，沒有就跳過，不會等待
//
// 指令格式（每行以換行結尾，最後的 seq 可以省略）：
//   F 150 [seq]   B 150 [seq]   L 150 [seq]   R 150 [seq]
//   S 0 [seq]     停止
//   C 1 [seq]     吸塵器開       C 0 [seq]     吸塵器關
//
// 每收到一行有效指令，就回覆「實際套用的狀態」：
//   K <seq> <方向> <速度> <吸塵器 0/1>
// 開機完成時送出：READY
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

// 超過這個時間沒收到馬達指令就停車（樹莓派每 20 ms 送一次）
const unsigned long MOTOR_TIMEOUT = 300;

// 超過這個時間完全沒收到任何指令就關吸塵器（設 0 可停用）
const unsigned long LINK_TIMEOUT = 2000;

// 每次 loop() 最多處理幾個字元，避免資料很多時看門狗檢查被延後
const byte MAX_CHARS_PER_LOOP = 64;

unsigned long lastMotorCommandTime = 0;
unsigned long lastAnyCommandTime = 0;

char currentDirection = 'S';
int currentSpeed = 0;
bool cleanerState = false;

// 序列埠接收緩衝區
char lineBuffer[24];
byte lineLength = 0;
bool lineOverflow = false;


// ==========================================
// CLEANER CONTROL
// ==========================================

void setCleaner(bool state) {

  cleanerState = state;

  // Active HIGH relay
  digitalWrite(cleaner, state ? HIGH : LOW);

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

  if (direction == 'S') {
    speedValue = 0;
  }

  // 樹莓派每 20 ms 會重送一次相同的狀態。
  // 狀態沒變就不重寫腳位，只更新看門狗時間。

  if (direction == currentDirection && speedValue == currentSpeed) {
    return;
  }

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

    default:

      stopMotors();

      break;
  }
}


// ==========================================
// REPLY: 回報實際狀態（不會阻塞）
// ==========================================

void sendAck(long seq) {

  // 傳送緩衝區空間不夠就跳過這次回覆，絕不等待

  if (Serial.availableForWrite() < 20) {
    return;
  }

  Serial.print('K');
  Serial.print(' ');
  Serial.print(seq);
  Serial.print(' ');
  Serial.print(currentDirection);
  Serial.print(' ');
  Serial.print(currentSpeed);
  Serial.print(' ');
  Serial.print(cleanerState ? 1 : 0);
  Serial.print('\n');

}


// ==========================================
// HANDLE ONE COMPLETE LINE
// ==========================================

void handleLine(char *line) {

  char command = line[0];

  // 第一個數字：速度或吸塵器狀態；第二個數字（可省略）：seq

  char *cursor = line + 1;

  long value = strtol(cursor, &cursor, 10);

  char *end = cursor;

  long seq = strtol(cursor, &end, 10);

  if (end == cursor) {
    seq = -1;
  }

  unsigned long now = millis();

  switch (command) {

    case 'F':
    case 'B':
    case 'L':
    case 'R':
    case 'S':

      executeCommand(command, (int) constrain(value, 0, 255));

      lastMotorCommandTime = now;

      break;

    case 'C':

      if (value == 1) {
        setCleaner(true);
      }
      else if (value == 0) {
        setCleaner(false);
      }

      break;

    default:

      // 看不懂的指令：為了安全直接停車，不回覆

      stopMotors();

      return;
  }

  lastAnyCommandTime = now;

  sendAck(seq);

}


// ==========================================
// NON-BLOCKING SERIAL READER
// ==========================================

void readSerial() {

  byte budget = MAX_CHARS_PER_LOOP;

  while (budget > 0 && Serial.available() > 0) {

    budget--;

    char c = (char) Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {

      if (!lineOverflow && lineLength > 0) {

        lineBuffer[lineLength] = '\0';

        handleLine(lineBuffer);

      }

      lineLength = 0;
      lineOverflow = false;

      continue;

    }

    if (lineLength < sizeof(lineBuffer) - 1) {

      lineBuffer[lineLength++] = c;

    } else {

      // 這一行太長（多半是雜訊），整行丟掉

      lineOverflow = true;

    }

  }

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

  setCleaner(false);

  stopMotors();

  Serial.begin(115200);

  lastMotorCommandTime = millis();
  lastAnyCommandTime = millis();

  // 告訴樹莓派：開機完成，可以開始送指令了

  Serial.println(F("READY"));

}


// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  readSerial();

  unsigned long now = millis();

  // 樹莓派停止送指令 → 停車

  if (
    currentDirection != 'S' &&
    now - lastMotorCommandTime > MOTOR_TIMEOUT
  ) {

    stopMotors();

  }

  // 樹莓派完全沒消息（當機、USB 被拔掉）→ 關吸塵器

  if (
    LINK_TIMEOUT > 0 &&
    cleanerState &&
    now - lastAnyCommandTime > LINK_TIMEOUT
  ) {

    setCleaner(false);

  }

}
