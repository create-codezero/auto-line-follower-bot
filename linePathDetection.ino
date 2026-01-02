/*
Line Sensor + Decision + Motor Control
8 IR Sensors (A0–A7)
WHITE = 1
BLACK = 0
TB6612FNG compatible logic
*/

// ---------- MOTOR PINS ----------
#define AIN1 7
#define AIN2 6
#define PWMA 10
#define BIN1 4
#define BIN2 3
#define PWMB 9
//--------------------------------------------------

const int numSensors = 8;
const int THRESHOLD = 350;

// SPEEDS
const int FAST = 160;
const int SLOW = 100;
const int TURN = 80;
const int STOP = 0;

int sensorRaw[8];
int sensorBinary[8];   // 1 = WHITE, 0 = BLACK

int allWhiteCount = 0; // END detection counter

void setup() {
  Serial.begin(9600);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);

  Serial.println("Line Logic + Motor Control (WHITE=1)\n");
}

void loop() {
  readSensors();
  decisionLogic();
  delay(100);
}

// ================= READ SENSORS =================
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorRaw[i] = analogRead(A0 + i);

    // WHITE = 1, BLACK = 0
    if (sensorRaw[i] < THRESHOLD)
      sensorBinary[i] = 1;
    else
      sensorBinary[i] = 0;
  }
}

// ================= MAIN LOGIC =================
void decisionLogic() {

  // Sensor groups
  bool rightWhite  = (sensorBinary[0] == 1 || sensorBinary[1] == 1);
  bool middleWhite = (sensorBinary[2] == 1 || sensorBinary[3] == 1 ||
                      sensorBinary[4] == 1 || sensorBinary[5] == 1);
  bool leftWhite   = (sensorBinary[6] == 1 || sensorBinary[7] == 1);

  bool allWhite = true;
  bool allBlack = true;

  for (int i = 0; i < 8; i++) {
    if (sensorBinary[i] == 0) allWhite = false;
    if (sensorBinary[i] == 1) allBlack = false;
  }

  // ---------- END (all white ×3) ----------
  if (allWhite) {
    allWhiteCount++;
  } else {
    allWhiteCount = 0;
  }

  if (allWhiteCount >= 3) {
    Serial.println("END → STOP");
    motorRun(STOP, STOP);
    return;
  }

  // ---------- T JUNCTION ----------
  if (allWhite) {
    Serial.println("T JUNCTION");
    motorRun(SLOW, SLOW);
    return;
  }

  // ---------- U TURN ----------
  if (middleWhite && !leftWhite && !rightWhite) {
    Serial.println("U TURN");
    motorRun(TURN, -TURN);
    return;
  }

  // ---------- LEFT TURN ----------
  if (leftWhite && middleWhite && !rightWhite) {
    Serial.println("LEFT TURN");
    motorRun(-TURN, TURN);
    return;
  }

  // ---------- RIGHT TURN ----------
  if (rightWhite && middleWhite && !leftWhite) {
    Serial.println("RIGHT TURN");
    motorRun(TURN, -TURN);
    return;
  }

  // ---------- LEFT T ----------
  if (middleWhite && leftWhite) {
    Serial.println("LEFT T");
    motorRun(SLOW, FAST);
    return;
  }

  // ---------- RIGHT T ----------
  if (middleWhite && rightWhite) {
    Serial.println("RIGHT T");
    motorRun(FAST, SLOW);
    return;
  }

  // ---------- STRAIGHT ----------
  if (middleWhite) {
    Serial.println("STRAIGHT");
    motorRun(FAST, FAST);
    return;
  }

  // ---------- LOST ----------
  Serial.println("LOST");
  motorRun(STOP, STOP);
}

// ================= MOTOR CONTROL =================
void motorRun(int right, int left) {
  motorA(right);
  motorB(left);
}

void motorA(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, speed);
  } else if (speed < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -speed);
  } else {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, 0);
  }
}

void motorB(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, speed);
  } else if (speed < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -speed);
  } else {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, 0);
  }
}
