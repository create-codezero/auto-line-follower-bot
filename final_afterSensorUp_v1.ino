// ============================================================
// 8-SENSOR WHITE LINE FOLLOWER WITH MAZE EXPLORATION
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
const int sensorPins[NUM_SENSORS] = {A0,A1,A2,A3,A4,A5,A6,A7};

const float weights[NUM_SENSORS] = {-3.5,-2.5,-1.5,-0.5,0.5,1.5,2.5,3.5};
const int THRESHOLD = 650;

// ----------------- CONTROL -----------------
const int BASE_SPEED = 150;
const int MAX_SPEED  = 230;
const float KP = 38.0;
const float PIVOT_THRESHOLD = 2.2;

// ----------------- MAZE STATE -----------------
enum TurnDecision { NONE, LEFT, RIGHT, STRAIGHT };
TurnDecision lastTurnDecision = NONE;

bool justUTurned = false;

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

  pinMode(AIN1,OUTPUT); pinMode(AIN2,OUTPUT); pinMode(PWMA,OUTPUT);
  pinMode(BIN1,OUTPUT); pinMode(BIN2,OUTPUT); pinMode(PWMB,OUTPUT);

  stopMotors();
  delay(100);
  Serial.println("Maze Exploring Line Follower Started");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  readSensors();

  float position;
  int whiteCount;
  bool seen = computePosition(position, whiteCount);

  // DEAD END → U TURN
  if (whiteCount == NUM_SENSORS) {
    Serial.println("Dead End - U Turn");
    performUTurn();
    return;
  }

  // INTERSECTION
  if (whiteCount >= 4) {
    handleIntersection();
    return;
  }

  if (seen) {
    lastSeenTime = millis();
    followLine(position);
  } else {
    recoverLine();
  }

  delay(10);
}

// ============================================================
// SENSOR
// ============================================================
void readSensors() {
  for (int i=0;i<NUM_SENSORS;i++) {
    sensorRaw[i] = analogRead(sensorPins[i]);
    sensorWhite[i] = sensorRaw[i] > THRESHOLD;
  }
}

bool computePosition(float &posOut, int &countOut) {
  float sum = 0;
  countOut = 0;

  for (int i=0;i<NUM_SENSORS;i++) {
    if (sensorWhite[i]) {
      sum += weights[i];
      countOut++;
    }
  }

  if (countOut == 0) return false;

  posOut = sum / countOut;

  if (posOut > 0.2) lastDirection = +1;
  else if (posOut < -0.2) lastDirection = -1;

  return true;
}

// ============================================================
// LINE FOLLOW
// ============================================================
void followLine(float position) {
  float correction = KP * position;
  int base = BASE_SPEED - min(abs(position)*30, 70);

  int left  = constrain(base - correction, 0, MAX_SPEED);
  int right = constrain(base + correction, 0, MAX_SPEED);

  if (abs(position) > PIVOT_THRESHOLD) {
    if (position > 0) pivotLeft(220);
    else pivotRight(220);
    return;
  }

  drive(left, right);
}

// ============================================================
// INTERSECTION LOGIC (EXPLORING)
// ============================================================
void handleIntersection() {
  Serial.println("Intersection");

  bool leftAvail   = sensorWhite[6] || sensorWhite[7];
  bool rightAvail  = sensorWhite[0] || sensorWhite[1];
  bool straightAvail = sensorWhite[3] || sensorWhite[4];

  // After U-turn → avoid repeating same path
  if (justUTurned) {
    justUTurned = false;

    if (straightAvail) {
      lastTurnDecision = STRAIGHT;
      drive(BASE_SPEED, BASE_SPEED);
      delay(180);
      return;
    }

    if (lastTurnDecision == LEFT && rightAvail) {
      lastTurnDecision = RIGHT;
      pivotRight(220); delay(180);
      return;
    }

    if (lastTurnDecision == RIGHT && leftAvail) {
      lastTurnDecision = LEFT;
      pivotLeft(220); delay(180);
      return;
    }
  }

  // Normal exploration priority: STRAIGHT → RIGHT → LEFT
  if (straightAvail) {
    lastTurnDecision = STRAIGHT;
    drive(BASE_SPEED, BASE_SPEED);
    delay(180);
  }
  else if (rightAvail) {
    lastTurnDecision = RIGHT;
    pivotRight(220); delay(180);
  }
  else if (leftAvail) {
    lastTurnDecision = LEFT;
    pivotLeft(220); delay(180);
  }
}

// ============================================================
// U TURN
// ============================================================
void performUTurn() {
  justUTurned = true;
  pivotRight(220);
  delay(350);  // ~180°
  stopMotors();
}

// ============================================================
// LOST LINE
// ============================================================
void recoverLine() {
  if (millis() - lastSeenTime < 120) return;

  if (lastDirection >= 0) pivotLeft(200);
  else pivotRight(200);

  delay(80);
  stopMotors();
}

// ============================================================
// MOTOR CONTROL
// ============================================================
void drive(int leftPWM, int rightPWM) {
  digitalWrite(BIN1,HIGH); digitalWrite(BIN2,LOW);
  digitalWrite(AIN1,HIGH); digitalWrite(AIN2,LOW);
  analogWrite(PWMB,leftPWM);
  analogWrite(PWMA,rightPWM);
}

void stopMotors() {
  analogWrite(PWMA,0);
  analogWrite(PWMB,0);
  digitalWrite(AIN1,LOW); digitalWrite(AIN2,LOW);
  digitalWrite(BIN1,LOW); digitalWrite(BIN2,LOW);
}

void pivotLeft(int pwm) {
  digitalWrite(BIN1,LOW); digitalWrite(BIN2,HIGH);
  digitalWrite(AIN1,HIGH); digitalWrite(AIN2,LOW);
  analogWrite(PWMB,pwm); analogWrite(PWMA,pwm);
}

void pivotRight(int pwm) {
  digitalWrite(AIN1,LOW); digitalWrite(AIN2,HIGH);
  digitalWrite(BIN1,HIGH); digitalWrite(BIN2,LOW);
  analogWrite(PWMA,pwm); analogWrite(PWMB,pwm);
}
