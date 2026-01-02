#include <EEPROM.h>

#define LEARN_MODE 0
#define FAST_MODE  1

int runMode = LEARN_MODE;

// ================= CONFIG =================
const int numSensors = 8;
const int THRESHOLD = 500;

// ================= MOTOR PINS =================
const int AIN1 = 7;
const int AIN2 = 6;
const int PWMA = 10;

const int BIN1 = 4;
const int BIN2 = 3;
const int PWMB = 9;

// ================= SPEEDS =================
const int motorSpeed = 50;
const int motorSpeedTurn = 90;
const int rotateSpeed = 90;

// ================= SENSOR ARRAYS =================
int sensorRaw[8];
int sensorBinary[8];

// ================= PATH STORAGE =================
char path[200];
int pathIndex = 0;
int replayIndex = 0;

// ================= STATE FLAGS =================
bool wasStraight = false;
bool deadEnd = false;
unsigned long lastStraightTime = 0;

// ================= SETUP =================
void setup() {
  Serial.begin(9600);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  if (runMode == FAST_MODE) {
    loadPathFromEEPROM();
  }
}

// ================= LOOP =================
void loop() {
  readSensors();

  bool allBlack = true;
  bool allWhite = true;

  for (int i = 0; i < numSensors; i++) {
    if (sensorBinary[i]) allBlack = false;
    else allWhite = false;
  }

  bool rightWhite  = sensorBinary[1];
  bool middleWhite = sensorBinary[2] || sensorBinary[3] || sensorBinary[4] || sensorBinary[5];
  bool leftWhite   = sensorBinary[6];

  // ================= FAST MODE =================
  if (runMode == FAST_MODE) {
    followStoredPath();
    return;
  }

  // ================= FALSE DEAD-END FIX =================
  if (middleWhite && !leftWhite && !rightWhite) {
    wasStraight = true;
    lastStraightTime = millis();
  }

  if (wasStraight && allBlack && millis() - lastStraightTime > 80) {
    deadEnd = true;
  }

  if (deadEnd) {
    uTurn();
    reducePath();
    deadEnd = false;
    return;
  }

  // ===================== YOUR ORIGINAL IF–ELSE =====================
  if (middleWhite && !leftWhite && !rightWhite) {
    forward();
  }

  // else if (!rightWhite && middleWhite && sensorBinary[6]) {
  //   slightLeft();
  //   storePath('L');
  // }

  else if (!rightWhite && middleWhite && sensorBinary[6]) {
    sharpLeft();
    storePath('L');
  }

  // else if (!leftWhite && middleWhite && sensorBinary[1]) {
  //   slightRight();
  //   storePath('R');
  // }

  else if (!leftWhite && middleWhite && sensorBinary[1]) {
    sharpRight();
    storePath('R');
  }

  else if (allWhite) {
    sharpRight();
    storePath('T');
  }

  delay(200);
}

// ================= MOTOR FUNCTIONS =================
void forward() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, motorSpeed);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, motorSpeed);
}

// void slightLeft() {
//   analogWrite(PWMA, motorSpeed);
//   analogWrite(PWMB, motorSpeed * 0.4);
// }

// void slightRight() {
//   analogWrite(PWMA, motorSpeed * 0.4);
//   analogWrite(PWMB, motorSpeed);
// }

void sharpLeft() {
  Serial.print("SHARP LEFT");
  Serial.println();

  // right
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  // left
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);

  analogWrite(PWMA, 150);
  analogWrite(PWMB, 0.75*motorSpeed);
  delay(350);   // ≈90°
}

void sharpRight() {
  Serial.print("SHARP RIGHT");
  Serial.println();
  // right
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  // left
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);

  analogWrite(PWMA, 0.75*motorSpeed);
  analogWrite(PWMB, 150);
  delay(350);   // ≈90°
}

void uTurn() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMA, rotateSpeed);
  analogWrite(PWMB, rotateSpeed);
  delay(750);   // ≈180°
}

// ================= PATH LOGIC =================
void storePath(char c) {
  path[pathIndex++] = c;
}

void reducePath() {
  if (pathIndex > 0) pathIndex--;
  savePathToEEPROM();
}

// ================= FAST RUN =================
void followStoredPath() {
  if (replayIndex >= pathIndex) {
    forward();
    return;
  }

  char move = path[replayIndex++];

  if (move == 'L') sharpLeft();
  else if (move == 'R') sharpRight();
  else forward();
}

// ================= EEPROM =================
void savePathToEEPROM() {
  EEPROM.write(0, pathIndex);
  for (int i = 0; i < pathIndex; i++) {
    EEPROM.write(i + 1, path[i]);
  }
}

void loadPathFromEEPROM() {
  pathIndex = EEPROM.read(0);
  for (int i = 0; i < pathIndex; i++) {
    path[i] = EEPROM.read(i + 1);
  }
}

// ================= SENSOR =================
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorRaw[i] = analogRead(A0 + i);
    sensorBinary[i] = (sensorRaw[i] > 670); // THRESHOLD KI JAGEH USING 670
  }
}
