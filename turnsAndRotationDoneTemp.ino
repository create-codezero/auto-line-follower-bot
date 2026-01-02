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

Motor Driver Pin Configuration:
Left Motor (Motor A):
  AIN1 = Pin 7 (direction pin 1)
  AIN2 = Pin 6 (direction pin 2)
  PWMA = Pin 10 (PWM speed control)

Right Motor (Motor B):
  BIN1 = Pin 4 (direction pin 1)
  BIN2 = Pin 3 (direction pin 2)
  PWMB = Pin 9 (PWM speed control)
*/

const int numSensors = 8;
const int THRESHOLD = 500;

// Motor control pins for L298N/L293D motor driver
// Left Motor (Motor A)
const int AIN1 = 7;   // Left motor direction pin 1
const int AIN2 = 6;   // Left motor direction pin 2
const int PWMA = 10;  // Left motor PWM speed control

// Right Motor (Motor B)
const int BIN1 = 4;   // Right motor direction pin 1
const int BIN2 = 3;   // Right motor direction pin 2
const int PWMB = 9;   // Right motor PWM speed control

// Motor speeds (adjust based on your needs)
const int motorSpeed = 150;    // Base speed (0-255)
const int turnSpeed = 180;     // Turning speed (0-255)
const int rotateSpeed = 200;   // Rotation speed for 360 (0-255)
const int correctionSpeed = 120; // Correction speed for line following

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
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  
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
      stopMotors();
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
    rotationStartTime = millis();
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
      delay(500); // Turn for 500ms
      stopMotors();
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
      delay(500); // Turn for 500ms
      stopMotors();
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
    Serial.println("STOP - No line detected");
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
// Note: For L298N/L293D motor driver:
// HIGH/LOW on AIN1/AIN2 or BIN1/BIN2 controls direction
// PWM value on PWMA/PWMB controls speed

void moveForward() {
  // Left motor forward: AIN1=LOW, AIN2=HIGH
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, motorSpeed);
  
  // Right motor forward: BIN1=LOW, BIN2=HIGH
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, motorSpeed);
}

void moveBackward() {
  // Left motor backward: AIN1=HIGH, AIN2=LOW
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, motorSpeed);
  
  // Right motor backward: BIN1=HIGH, BIN2=LOW
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, motorSpeed);
}

void turnLeft() {
  // For left turn: Right motor forward, left motor backward or stopped
  // Left motor backward (or stop): AIN1=HIGH, AIN2=LOW
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, turnSpeed);
  
  // Right motor forward: BIN1=LOW, BIN2=HIGH
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, turnSpeed);
}

void turnRight() {
  // For right turn: Left motor forward, right motor backward or stopped
  // Left motor forward: AIN1=LOW, AIN2=HIGH
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, turnSpeed);
  
  // Right motor backward (or stop): BIN1=HIGH, BIN2=LOW
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, turnSpeed);
}

void adjustLeft() {
  // Gentle left correction: Slow left motor, normal right motor
  // Left motor forward (slow): AIN1=LOW, AIN2=HIGH
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, correctionSpeed);
  
  // Right motor forward (normal): BIN1=LOW, BIN2=HIGH
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, motorSpeed);
}

void adjustRight() {
  // Gentle right correction: Normal left motor, slow right motor
  // Left motor forward (normal): AIN1=LOW, AIN2=HIGH
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, motorSpeed);
  
  // Right motor forward (slow): BIN1=LOW, BIN2=HIGH
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, correctionSpeed);
}

void stopMotors() {
  // Stop both motors: Set both direction pins to LOW
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
  
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, 0);
}

void rotateClockwise360() {
  // Rotate clockwise: Left motor forward, right motor backward
  // Left motor forward: AIN1=LOW, AIN2=HIGH
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, rotateSpeed);
  
  // Right motor backward: BIN1=HIGH, BIN2=LOW
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, rotateSpeed);
}

void rotateCounterClockwise360() {
  // Rotate counter-clockwise: Left motor backward, right motor forward
  // Left motor backward: AIN1=HIGH, AIN2=LOW
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, rotateSpeed);
  
  // Right motor forward: BIN1=LOW, BIN2=HIGH
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, rotateSpeed);
}

void startRotation360() {
  Serial.println("Starting 360 degree rotation to find white line");
  rotateClockwise360();
}

void handleRotation360() {
  unsigned long currentTime = millis();
  
  // Continue rotating
  rotateClockwise360();
  
  // Check for timeout (5 seconds max rotation)
  if (currentTime - rotationStartTime > 5000) {
    isRotating360 = false;
    stopMotors();
    Serial.println("Rotation timeout - no white line found");
  }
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