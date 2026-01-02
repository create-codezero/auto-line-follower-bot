/*
Line Sensor Test – Fixed White / Black Detection
Hardware: 8 IR Sensors (A0–A7)
Rule:
  RAW < 350  → WHITE
  RAW ≥ 350  → BLACK
  
Motor Control Logic Implementation:
- Right sensors: s0, s1
- Middle sensors: s2, s3, s4, s5
- Left sensors: s6, s7
*/

const int numSensors = 8;
const int THRESHOLD = 500;

// Motor control pins (adjust according to your wiring)
const int leftMotor1 = 2;   // Left motor control pin 1
const int leftMotor2 = 3;   // Left motor control pin 2
const int leftMotorPWM = 5; // Left motor speed control (PWM)
const int rightMotor1 = 4;  // Right motor control pin 1
const int rightMotor2 = 7;  // Right motor control pin 2
const int rightMotorPWM = 6;// Right motor speed control (PWM)

const int motorSpeed = 150;  // Base speed (0-255)
const int turnSpeed = 180;   // Turning speed (0-255)
const int rotateSpeed = 200; // Rotation speed for 360 (0-255)

int sensorRaw[8];
int sensorBinary[8];   // 0 = WHITE, 1 = BLACK
int prevSensorBinary[8]; // Previous sensor state

// State tracking variables
bool wasMiddleWhite = false;
bool wasAllWhite = false;
bool wasLeftMiddleWhite = false;
bool wasRightMiddleWhite = false;
bool isRotating360 = false;
unsigned long rotationStartTime = 0;
const unsigned long rotationCheckInterval = 100; // Check every 100ms during rotation

void setup() {
  Serial.begin(9600);
  Serial.println("Fixed Threshold Line Sensor Test");
  Serial.println("WHITE < 350 | BLACK >= 350\n");
  
  // Initialize motor pins
  pinMode(leftMotor1, OUTPUT);
  pinMode(leftMotor2, OUTPUT);
  pinMode(leftMotorPWM, OUTPUT);
  pinMode(rightMotor1, OUTPUT);
  pinMode(rightMotor2, OUTPUT);
  pinMode(rightMotorPWM, OUTPUT);
  
  // Initialize previous sensor state
  for (int i = 0; i < numSensors; i++) {
    prevSensorBinary[i] = 0;
  }
}

void loop() {
  readSensors();
  
  // Check for all black (binary 0) condition
  bool allBlack = true;
  bool allWhite = true;
  for (int i = 0; i < numSensors; i++) {
    if (sensorBinary[i] == 1) allBlack = false;
    if (sensorBinary[i] == 0) allWhite = false;
  }
  
  // Check current sensor groupings
  bool rightWhite = (sensorBinary[0] == 1 || sensorBinary[1] == 1);
  bool middleWhite = (sensorBinary[2] == 1 || sensorBinary[3] == 1 || 
                      sensorBinary[4] == 1 || sensorBinary[5] == 1);
  bool leftWhite = (sensorBinary[6] == 1 || sensorBinary[7] == 1);
  bool leftMiddleWhite = (leftWhite && middleWhite);
  bool rightMiddleWhite = (rightWhite && middleWhite);
  
  // Check previous sensor groupings from last reading
  bool prevRightWhite = (prevSensorBinary[0] == 1 || prevSensorBinary[1] == 1);
  bool prevMiddleWhite = (prevSensorBinary[2] == 1 || prevSensorBinary[3] == 1 || 
                          prevSensorBinary[4] == 1 || prevSensorBinary[5] == 1);
  bool prevLeftWhite = (prevSensorBinary[6] == 1 || prevSensorBinary[7] == 1);
  bool prevAllWhite = true;
  for (int i = 0; i < numSensors; i++) {
    if (prevSensorBinary[i] == 0) {
      prevAllWhite = false;
      break;
    }
  }
  
  // Handle 360-degree rotation state
  if (isRotating360) {
    handleRotation360();
    
    // Check if we found a white line during rotation
    if (rightWhite || middleWhite || leftWhite) {
      isRotating360 = false;
      Serial.println("Found white line during rotation! Stopping rotation.");
    }
    
    // Update previous sensor state and exit early
    updatePreviousSensors();
    return;
  }
  
  // Handle all black condition - start 360 rotation
  if (allBlack) {
    Serial.println("All sensors black - Starting 360 degree rotation");
    startRotation360();
    isRotating360 = true;
    updatePreviousSensors();
    return;
  }
  
  // Check for transitions from previous state
  
  // U-turn detection: previously at least one middle white, now all black
  // (Already handled by allBlack condition above, but keeping for clarity)
  
  // T-intersection detection: previously all white, now all black
  // (Already handled by allBlack condition above)
  
  // LEFT turn detection: previously left+middle white, now all black
  if (!allBlack && prevLeftWhite && prevMiddleWhite && !prevRightWhite) {
    // Check if we have a transition to all black
    bool nowAllBlack = true;
    for (int i = 0; i < numSensors; i++) {
      if (sensorBinary[i] == 1) {
        nowAllBlack = false;
        break;
      }
    }
    if (nowAllBlack) {
      Serial.println("LEFT turn detected");
      turnLeft();
      delay(300); // Turn for 300ms
      updatePreviousSensors();
      return;
    }
  }
  
  // RIGHT turn detection: previously right+middle white, now all black
  if (!allBlack && prevRightWhite && prevMiddleWhite && !prevLeftWhite) {
    // Check if we have a transition to all black
    bool nowAllBlack = true;
    for (int i = 0; i < numSensors; i++) {
      if (sensorBinary[i] == 1) {
        nowAllBlack = false;
        break;
      }
    }
    if (nowAllBlack) {
      Serial.println("RIGHT turn detected");
      turnRight();
      delay(300); // Turn for 300ms
      updatePreviousSensors();
      return;
    }
  }
  
  // RIGHT T detection: middle+right white then all black
  // (Same as RIGHT turn detection above)
  
  // LEFT T detection: middle+left white then all black  
  // (Same as LEFT turn detection above)
  
  // STRAIGHT: at least one of the middle sensors
  if (middleWhite) {
    Serial.println("STRAIGHT");
    moveForward();
  }
  // Line following corrections
  else if (leftWhite && !rightWhite) {
    Serial.println("Adjusting LEFT");
    adjustLeft();
  }
  else if (rightWhite && !leftWhite) {
    Serial.println("Adjusting RIGHT");
    adjustRight();
  }
  // If only left or right sensors see white (sharp turns)
  else if (leftWhite && !middleWhite) {
    Serial.println("Sharp LEFT");
    turnLeft();
  }
  else if (rightWhite && !middleWhite) {
    Serial.println("Sharp RIGHT");
    turnRight();
  }
  else {
    // Default to stop if no condition matches
    stopMotors();
  }
  
  printSensorStatus();
  
  // Update previous sensor state
  updatePreviousSensors();
  
  delay(50); // Small delay for motor control responsiveness
}

// ================= READ SENSORS =================
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorRaw[i] = analogRead(A0 + i);
    // FIXED rule
    if (sensorRaw[i] > THRESHOLD)
      sensorBinary[i] = 1;   // WHITE
    else
      sensorBinary[i] = 0;   // BLACK
  }
}

// ================= UPDATE PREVIOUS SENSORS =================
void updatePreviousSensors() {
  for (int i = 0; i < numSensors; i++) {
    prevSensorBinary[i] = sensorBinary[i];
  }
}

// ================= MOTOR CONTROL FUNCTIONS =================
void moveForward() {
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  analogWrite(leftMotorPWM, motorSpeed);
  
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  analogWrite(rightMotorPWM, motorSpeed);
}

void moveBackward() {
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, HIGH);
  analogWrite(leftMotorPWM, motorSpeed);
  
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, HIGH);
  analogWrite(rightMotorPWM, motorSpeed);
}

void turnLeft() {
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, HIGH);
  analogWrite(leftMotorPWM, turnSpeed);
  
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  analogWrite(rightMotorPWM, turnSpeed);
}

void turnRight() {
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  analogWrite(leftMotorPWM, turnSpeed);
  
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, HIGH);
  analogWrite(rightMotorPWM, turnSpeed);
}

void adjustLeft() {
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  analogWrite(leftMotorPWM, motorSpeed / 2); // Slow left motor
  
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  analogWrite(rightMotorPWM, motorSpeed); // Full right motor
}

void adjustRight() {
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  analogWrite(leftMotorPWM, motorSpeed); // Full left motor
  
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  analogWrite(rightMotorPWM, motorSpeed / 2); // Slow right motor
}

void stopMotors() {
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, LOW);
  analogWrite(leftMotorPWM, 0);
  
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, LOW);
  analogWrite(rightMotorPWM, 0);
}

void rotateClockwise360() {
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  analogWrite(leftMotorPWM, rotateSpeed);
  
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, HIGH);
  analogWrite(rightMotorPWM, rotateSpeed);
}

void startRotation360() {
  Serial.println("Starting 360 degree rotation to find white line");
  rotationStartTime = millis();
  rotateClockwise360();
}

void handleRotation360() {
  unsigned long currentTime = millis();
  
  // Continue rotating
  rotateClockwise360();
  
  // Optional: You can add a timeout here if needed
  // if (currentTime - rotationStartTime > 5000) { // Stop after 5 seconds
  //   isRotating360 = false;
  //   stopMotors();
  //   Serial.println("Rotation timeout - no white line found");
  // }
}

// ================= PRINT OUTPUT =================
void printSensorStatus() {
  bool whiteDetected = false;

  for (int i = 0; i < numSensors; i++) {
    Serial.print("S");
    Serial.print(i);
    Serial.print(":");

    if (!sensorBinary[i]) {
      Serial.print("B(");  // BLACK
    } else {
      Serial.print("W(");  // WHITE
      whiteDetected = true;
    }

    Serial.print(sensorRaw[i]);
    Serial.print(")  ");
  }

  Serial.println();

  Serial.print("Binary: ");
  for (int i = 0; i < numSensors; i++) {
    Serial.print(sensorBinary[i]);
    Serial.print(" ");
  }

  Serial.println();
  Serial.println(whiteDetected ? "Only White Detected" : "Black Surface Detected");
  Serial.println("----------------------------------");
}