// ============================================================
// OPTIMIZED 8-SENSOR MAZE EXPLORER (LEFT-HAND RULE)
// Arduino Nano + TB6612FNG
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
const int BASE_SPEED = 140;
const int MAX_SPEED  = 220;
const float KP = 42.0; // Increased slightly for tighter response
const float PIVOT_THRESHOLD = 2.5;

// ----------------- STATE -----------------
int sensorRaw[NUM_SENSORS];
bool sensorWhite[NUM_SENSORS];
int lastDirection = 0;
unsigned long lastSeenTime = 0;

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

  // 1. DETECT INTERSECTION OR DEAD END
  // We check for intersections if many sensors see white
  if (whiteCount >= 5 || (sensorWhite[0] && sensorWhite[7])) {
    handleIntersection();
    return;
  }

  // 2. DEAD END (All Black)
  if (!seen && (millis() - lastSeenTime > 150)) {
    performUTurn();
    return;
  }

  // 3. NORMAL LINE FOLLOWING
  if (seen) {
    lastSeenTime = millis();
    followLine(position);
  } else {
    recoverLine();
  }
}

// ============================================================
// LOGIC: THE LEFT-HAND RULE (LHR)
// ============================================================
void handleIntersection() {
  stopMotors(); // Brief pause for stability
  
  // Nudge forward slightly to see the intersection type
  drive(BASE_SPEED, BASE_SPEED);
  delay(50); 
  readSensors();

  bool leftAvail    = false;
  bool rightAvail   = false;
  bool straightAvail = false;

  // Check for Left/Right while nudging
  unsigned long nudgeStart = millis();
  while(millis() - nudgeStart < 150) {
    readSensors();
    if (sensorWhite[0] || sensorWhite[1]) rightAvail = true;
    if (sensorWhite[6] || sensorWhite[7]) leftAvail = true;
    drive(BASE_SPEED, BASE_SPEED);
  }
  
  // After nudge, check if line still exists ahead
  readSensors();
  int count; float pos;
  if (computePosition(pos, count)) straightAvail = true;

  // LEFT HAND RULE PRIORITY: Left > Straight > Right
  if (leftAvail) {
    pivotLeftUntilLine();
  } 
  else if (straightAvail) {
    // Just keep going (already nudged forward)
  } 
  else if (rightAvail) {
    pivotRightUntilLine();
  } 
  else {
    performUTurn();
  }
}

// ============================================================
// SMART PIVOTS (Turns until line is found)
// ============================================================
void pivotLeftUntilLine() {
  pivotLeft(200);
  delay(200); // Get off current line
  while (true) {
    readSensors();
    if (sensorWhite[3] || sensorWhite[4]) break; // Found center
  }
}

void pivotRightUntilLine() {
  pivotRight(200);
  delay(200); // Get off current line
  while (true) {
    readSensors();
    if (sensorWhite[3] || sensorWhite[4]) break; // Found center
  }
}

void performUTurn() {
  pivotRight(200);
  delay(400); 
  while (true) {
    readSensors();
    if (sensorWhite[3] || sensorWhite[4]) break;
  }
  lastSeenTime = millis();
}

// ============================================================
// SENSOR & MOTOR CORE
// ============================================================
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
  float correction = KP * position;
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
  analogWrite(PWMA, 0); analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
}

void pivotLeft(int pwm) {
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH);
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
  analogWrite(PWMB, pwm); analogWrite(PWMA, pwm);
}

void pivotRight(int pwm) {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  analogWrite(PWMA, pwm); analogWrite(PWMB, pwm);
}