#include <EEPROM.h>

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
const int motorSpeed = 150;
const int rotateSpeed = 200;

// ================= SENSOR ARRAYS =================
int sensorRaw[8];
int sensorBinary[8];
int prevSensorBinary[8];

// ================= PATH STORAGE =================
char pathArray[200];
int pathIndex = 0;

// ================= STATE FLAGS =================
bool wasMovingStraight = false;
bool deadEndDetected = false;

void setup() {
  Serial.begin(9600);
  Serial.println("Maze Solver with U-Turn & Path Reduction");

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  for (int i = 0; i < numSensors; i++) {
    prevSensorBinary[i] = 0;
  }
}

void loop() {
  readSensors();

  bool allBlack = true;
  bool allWhite = true;

  for (int i = 0; i < numSensors; i++) {
    if (sensorBinary[i] == 1) allBlack = false;
    if (sensorBinary[i] == 0) allWhite = false;
  }

  bool rightWhite  = sensorBinary[0] || sensorBinary[1];
  bool middleWhite = sensorBinary[2] || sensorBinary[3] || sensorBinary[4] || sensorBinary[5];
  bool leftWhite   = sensorBinary[6] || sensorBinary[7];

  // ================= DEAD END (U-TURN) =================
  if (wasMovingStraight && allBlack) {
    deadEndDetected = true;
  }

  if (deadEndDetected) {
    performUTurn();
    reducePathOnUTurn();
    deadEndDetected = false;
    return;
  }

  // ================= STRAIGHT =================
  if (middleWhite && !leftWhite && !rightWhite) {
    moveForward();
    wasMovingStraight = true;
  }

  // ================= LEFT TURN =================
  else if (leftWhite && middleWhite) {
    moveLeftSharp();
    storePath('L');
    wasMovingStraight = false;
  }

  // ================= RIGHT TURN =================
  else if (rightWhite && middleWhite) {
    moveRightSharp();
    storePath('R');
    wasMovingStraight = false;
  }

  // ================= T-JUNCTION =================
  else if (allWhite) {
    moveLeftSharp();           // Left-hand rule
    storePath('T');
    wasMovingStraight = false;
  }

  printPath();
  delay(300);
}

// ================= MOTOR FUNCTIONS =================
void moveForward() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, motorSpeed);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, motorSpeed);
}

void moveLeftSharp() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, rotateSpeed);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, rotateSpeed);
}

void moveRightSharp() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, rotateSpeed);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, rotateSpeed);
}

void performUTurn() {
  Serial.println("U-TURN");

  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, rotateSpeed);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, rotateSpeed);

  delay(800);  // Adjust for 180°
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

// ================= PATH LOGIC =================
void storePath(char dir) {
  pathArray[pathIndex++] = dir;
}

void reducePathOnUTurn() {
  if (pathIndex == 0) return;

  char last = pathArray[pathIndex - 1];

  // Standard maze path reduction rules
  if (last == 'L' || last == 'R' || last == 'T') {
    pathIndex--;
    Serial.println("Path Reduced");
  }
}

// ================= SENSOR FUNCTIONS =================
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorRaw[i] = analogRead(A0 + i);
    sensorBinary[i] = (sensorRaw[i] > THRESHOLD) ? 1 : 0;
  }
}

// ================= DEBUG =================
void printPath() {
  Serial.print("Path: ");
  for (int i = 0; i < pathIndex; i++) {
    Serial.print(pathArray[i]);
    Serial.print(" ");
  }
  Serial.println();
}
