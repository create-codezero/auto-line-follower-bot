/*
Line Follower Robot
TB6612FNG + 8 Sensors
Automatic calibration and white line detection
*/

//--------Pin definitions for TB6612FNG Motor Driver----
#define AIN1 7
#define AIN2 6
#define PWMA 10
#define BIN1 4
#define BIN2 3
#define PWMB 9
//------------------------------------------------------

bool isBlackLine = 0;  // 0 = white line
const unsigned int numSensors = 8;

int P, D, I, previousError, PIDvalue;
double error;
int lsp, rsp;
int lfSpeed = 150;
int currentSpeed = 40;

// Sensor weights (adjusted for 8 sensors)
int sensorWeight[8] = {14, 10, 6, 2, -2, -6, -10, -14};

int activeSensors;
float Kp = 0.75;   // PID values
float Kd = 0.0;
float Ki = 0.0001;

int onLine = 1;
int minValues[8], maxValues[8], threshold[8], sensorValue[8], sensorArray[8];

void setup() {
  Serial.begin(9600);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(13, OUTPUT);  // optional LED

  // Auto calibration at startup
  calibrateSensors();
  Serial.println("Calibration done. Starting line follower...");
}

void loop() {
  readLine();

  if (onLine == 1) {  
    linefollow();
    digitalWrite(13, HIGH);
  } else {
    digitalWrite(13, LOW);
    // simple turn if completely off line
    if (error < 1000) {
      motor1run(-100);
      motor2run(100);
    } else if (error > -1000) {
      motor1run(100);
      motor2run(-100);
    }
  }

  // gradually reach target speed
  if (currentSpeed < lfSpeed) currentSpeed++;
}

void linefollow() {
  error = 0;
  activeSensors = 0;

  for (int i = 0; i < numSensors; i++) {
    error += sensorWeight[i] * sensorArray[i] * sensorValue[i];
    activeSensors += sensorArray[i];
  }
  error = error / activeSensors;

  P = error;
  I = I + error;
  D = error - previousError;

  PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);
  previousError = error;

  if(PIDvalue >= 0){
    lsp = currentSpeed - 1.5*PIDvalue;
    rsp = currentSpeed + (5*PIDvalue);
  }else{
    lsp = currentSpeed - 5*PIDvalue;
    rsp = currentSpeed + 1.5*PIDvalue;
  }

  lsp = constrain(lsp, -70, 255);
  rsp = constrain(rsp, -70, 255);


  motor1run(rsp);
  motor2run(lsp);
}

void readLine() {
  onLine = 0;

  for (int i = 0; i < numSensors; i++) {
    int raw = analogRead(A0 + i);
    if (isBlackLine) sensorValue[i] = raw;
    else sensorValue[i] = 1023 - raw;  // inverted for white line

    sensorArray[i] = sensorValue[i] > threshold[i];  
    if (sensorArray[i]) onLine = 1;
  }
}

void calibrateSensors() {
  Serial.println("Calibrating... move robot over line and surface.");

  for (int i = 0; i < numSensors; i++) {
    minValues[i] = 1023;
    maxValues[i] = 0;
  }

  unsigned long startTime = millis();
  while (millis() - startTime < 4000) { // 4 seconds calibration
    for (int i = 0; i < numSensors; i++) {
      int raw = analogRead(A0 + i);
      if (raw < minValues[i]) minValues[i] = raw;
      if (raw > maxValues[i]) maxValues[i] = raw;
    }
  }

  for (int i = 0; i < numSensors; i++) {
    threshold[i] = ((minValues[i] + maxValues[i]) / 2) + 10;
    Serial.print("Sensor "); Serial.print(i);
    Serial.print(" min="); Serial.print(minValues[i]);
    Serial.print(" max="); Serial.print(maxValues[i]);
    Serial.print(" threshold="); Serial.println(threshold[i]);
  }
}

void motor1run(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, -255, 255);
  if (motorSpeed > 0) {
    digitalWrite(AIN1, 1);
    digitalWrite(AIN2, 0);
    analogWrite(PWMA, motorSpeed);
  } else if (motorSpeed < 0) {
    digitalWrite(AIN1, 0);
    digitalWrite(AIN2, 1);
    analogWrite(PWMA, abs(motorSpeed));
  } else {
    digitalWrite(AIN1, 1);
    digitalWrite(AIN2, 1);
    analogWrite(PWMA, 0);
  }
}

void motor2run(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, -255, 255);
  if (motorSpeed > 0) {
    digitalWrite(BIN1, 1);
    digitalWrite(BIN2, 0);
    analogWrite(PWMB, motorSpeed);
  } else if (motorSpeed < 0) {
    digitalWrite(BIN1, 0);
    digitalWrite(BIN2, 1);
    analogWrite(PWMB, abs(motorSpeed));
  } else {
    digitalWrite(BIN1, 1);
    digitalWrite(BIN2, 1);
    analogWrite(PWMB, 0);
  }
}