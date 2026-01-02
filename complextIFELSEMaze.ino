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
bool wasStraight = false;
bool deadEnd = false;

void setup() {
  Serial.begin(9600);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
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

  // ================= DEAD END CHECK =================
  if (wasStraight && allBlack) {
    deadEnd = true;
  }

  if (deadEnd) {
    performUTurn();
    reducePath();
    deadEnd = false;
    return;
  }

  // ===================== YOUR ORIGINAL IF–ELSE =====================
  if (middleWhite && !leftWhite && !rightWhite) {
    // Move forward
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, motorSpeed);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, motorSpeed);

    wasStraight = true;
  }

  else if (!rightWhite && middleWhite && sensorBinary[6]) {
    // Slight left turn
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, motorSpeed);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0.4 * motorSpeed);

    storePath('L');
    wasStraight = false;
  }

  else if (!rightWhite && middleWhite && sensorBinary[6] && sensorBinary[7]) {
    // Sharp left turn
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, motorSpeed);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0.15 * motorSpeed);

    storePath('L');
    wasStraight = false;
  }

  else if (!leftWhite && middleWhite && sensorBinary[1]) {
    // Slight right turn
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0.4 * motorSpeed);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, motorSpeed);

    storePath('R');
    wasStraight = false;
  }

  else if (!leftWhite && middleWhite && sensorBinary[1] && sensorBinary[0]) {
    // Sharp right turn
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0.15 * motorSpeed);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, motorSpeed);

    storePath('R');
    wasStraight = false;
  }

  else if (allWhite) {
    // T-turn
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, motorSpeed);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0.15 * motorSpeed);

    storePath('T');
    wasStraight = false;
  }

  printPath();
  delay(300);
}

// ================= U-TURN =================
void performUTurn() {
  Serial.println("DEAD END - U TURN");

  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, rotateSpeed);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, rotateSpeed);

  delay(800);  // Tune for 180°
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

// ================= PATH FUNCTIONS =================
void storePath(char c) {
  pathArray[pathIndex++] = c;
}

void reducePath() {
  if (pathIndex == 0) return;

  char last = pathArray[pathIndex - 1];

  if (last == 'L' || last == 'R' || last == 'T') {
    pathIndex--;
    Serial.println("PATH REDUCED");
  }
}

// ================= SENSOR =================
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorRaw[i] = analogRead(A0 + i);
    sensorBinary[i] = (sensorRaw[i] > THRESHOLD) ? 1 : 0;
  }
}

// ================= DEBUG =================
void printPath() {
  Serial.print("PATH: ");
  for (int i = 0; i < pathIndex; i++) {
    Serial.print(pathArray[i]);
    Serial.print(" ");
  }
  Serial.println();
}
