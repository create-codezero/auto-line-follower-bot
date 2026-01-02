/*
Line Sensor Test – Fixed White / Black Detection
Hardware: 8 IR Sensors (A0–A7)
Rule:
  RAW < 350  → WHITE
  RAW ≥ 350  → BLACK
*/

const int numSensors = 8;
const int THRESHOLD = 500;

int sensorRaw[8];
int sensorBinary[8];   // 0 = WHITE, 1 = BLACK

void setup() {
  Serial.begin(9600);
}

void loop() {
  readSensors();
  printSensorStatus();
  delay(400);
}

// ================= READ SENSORS =================
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorRaw[i] = analogRead(A0 + i);
    Serial.print(sensorRaw[i]);
    Serial.print(", ");
    // FIXED rule
    if (sensorRaw[i] > THRESHOLD)
      sensorBinary[i] = 1;   // WHITE
    else
      sensorBinary[i] = 0;   // BLACK
  }
  Serial.println();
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
