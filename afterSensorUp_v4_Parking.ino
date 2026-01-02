// ============================================================
// OPTIMIZED 8-SENSOR MAZE EXPLORER (WITH AUTO-STOP)
// ============================================================

// ----------------- MOTOR PINS -----------------
const int AIN1 = 7;
const int AIN2 = 6;
const int PWMA = 10;
const int BIN1 = 4;
const int BIN2 = 3;
const int PWMB = 9;

// ----------------- SENSOR CONFIG -----------------
const int NUM_SENSORS = 8;
const int sensorPins[NUM_SENSORS] = {A0, A1, A2, A3, A4, A5, A6, A7};
const float weights[NUM_SENSORS] = {-3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5};
const int THRESHOLD = 650; 

// ----------------- CONTROL -----------------
const int BASE_SPEED = 170; // 150, 150, 170
const int MAX_SPEED  = 220; // 220, 240, 220
const float STRICTNESS = 66.5; // 55, 58.5, 66.5
const float PIVOT_THRESHOLD = 2.5;

// ----------------- STATE -----------------
int sensorRaw[NUM_SENSORS];
bool sensorWhite[NUM_SENSORS];
int lastDirection = 0;
unsigned long lastSeenTime = 0;

// ----------------- PARKING CONFIG (NEW) -----------------
const int PARK_SPEED = 110;
const int PARK_STEP_TIME = 18;
const int PARK_STEPS = 14;
const int REQUIRED_STABLE = 4;
int allWhiteCounter = 0;

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  stopMotors();
  delay(500);
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  readSensors();

  float position;
  int whiteCount;
  bool seen = computePosition(position, whiteCount);

  // 1. FINISH LINE DETECTION (ALL WHITE)
  if (whiteCount == NUM_SENSORS) {
    handleParking();
    return;
  }

  // 2. INTERSECTION
  if (whiteCount >= 5 || (sensorWhite[0] && sensorWhite[7])) {
    handleIntersection();
    return;
  }

  // 3. DEAD END
  if (!seen && (millis() - lastSeenTime > 150)) {
    performUTurn();
    return;
  }

  // 4. NORMAL FOLLOW
  if (seen) {
    lastSeenTime = millis();
    followLine(position);
  } else {
    recoverLine();
  }
}

// ============================================================
// PARKING / FINISH LOGIC (FIXED)
// ============================================================
void handleParking() {

  allWhiteCounter = 0;

  // Disable correction memory
  lastDirection = 0;

  // Controlled straight-only entry
  for (int step = 0; step < PARK_STEPS; step++) {

    drive(PARK_SPEED, PARK_SPEED);
    delay(PARK_STEP_TIME);
    stopMotors();

    readSensors();

    if (areAllSensorsWhite()) {
      allWhiteCounter++;
    } else {
      allWhiteCounter = 0;
    }

    if (allWhiteCounter >= REQUIRED_STABLE) {
      break;
    }
  }

  // Final lock-in movement
  drive(PARK_SPEED, PARK_SPEED);
  delay(40);

  brakeMotors();

  finishMaze();
}

bool areAllSensorsWhite() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sensorWhite[i]) return false;
  }
  return true;
}

// ============================================================
// ORIGINAL FUNCTIONS (UNCHANGED BELOW)
// ============================================================

void finishMaze() {
  stopMotors();
  Serial.println("MAZE COMPLETED - STOPPING");
  while(true);
}

void handleIntersection() {
  stopMotors(); 
  drive(BASE_SPEED, BASE_SPEED);
  delay(50); 
  readSensors();

  bool leftAvail = false, rightAvail = false, straightAvail = false;

  unsigned long nudgeStart = millis();
  while(millis() - nudgeStart < 150) {
    readSensors();
    if (sensorWhite[0] || sensorWhite[1]) rightAvail = true;
    if (sensorWhite[6] || sensorWhite[7]) leftAvail = true;
    drive(BASE_SPEED, BASE_SPEED);
  }

  readSensors();
  int count; float pos;
  if (computePosition(pos, count)) straightAvail = true;

  if (leftAvail) pivotLeftUntilLine();
  else if (straightAvail) {}
  else if (rightAvail) pivotRightUntilLine();
  else performUTurn();
}


void pivotLeftUntilLine() {
  pivotLeft(200);
  delay(200);
  while (true) {
    readSensors();
    if (sensorWhite[3] || sensorWhite[4]) break;
  }
}

void pivotRightUntilLine() {
  pivotRight(200);
  delay(200);
  while (true) {
    readSensors();
    if (sensorWhite[3] || sensorWhite[4]) break;
  }
}

void performUTurn() {
  pivotRight(200);
  delay(400);
  while (true) {
    readSensors();
    if (sensorWhite[3] || sensorWhite[4]) break;
    // if (sensorWhite[4] || sensorWhite[5]) break;

  }
  lastSeenTime = millis();
}

void readSensors() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorRaw[i] = analogRead(sensorPins[i]);
    sensorWhite[i] = sensorRaw[i] > THRESHOLD;
  }
}

bool computePosition(float &posOut, int &countOut) {
  float sum = 0;
  countOut = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sensorWhite[i]) {
      sum += weights[i];
      countOut++;
    }
  }
  if (countOut == 0) return false;
  posOut = sum / countOut;
  if (posOut > 0.2) lastDirection = 1;
  else if (posOut < -0.2) lastDirection = -1;
  return true;
}

void followLine(float position) {
  float correction = STRICTNESS * position;
  int left  = constrain(BASE_SPEED - correction, 0, MAX_SPEED);
  int right = constrain(BASE_SPEED + correction, 0, MAX_SPEED);
  drive(left, right);
}

void recoverLine() {
  if (lastDirection >= 0) pivotLeft(180);
  else pivotRight(180);
}

void drive(int leftPWM, int rightPWM) {
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
  analogWrite(PWMB, leftPWM);
  analogWrite(PWMA, rightPWM);
}

void stopMotors() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

void brakeMotors() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
  delay(40);
  stopMotors();
}

void pivotLeft(int pwm) {
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH);
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
  analogWrite(PWMB, pwm);
  analogWrite(PWMA, pwm);
}

void pivotRight(int pwm) {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  analogWrite(PWMA, pwm);
  analogWrite(PWMB, pwm);
}
