#include <QTRSensors.h>
#include <SparkFun_TB6612.h>

// --- Pin Definitions ---
#define PWMA 10
#define PWMB 11
#define STBY 12
#define BTN 4
#define AIN1 6 // RIGHT motor
#define AIN2 7 // RIGHT motor
#define BIN1 8 // LEFT motor
#define BIN2 9 // LEFT motor
#define SENSOR_SAMPLES 3

// --- Motor setup ---
const int offsetA = -1;  // adjust direction if needed
const int offsetB = 1;

Motor rightMotor = Motor(AIN1, AIN2, PWMA, offsetA, STBY);
Motor leftMotor  = Motor(BIN1, BIN2, PWMB, offsetB, STBY);

// --- QTR setup ---
QTRSensors qtr;
uint16_t sensorValues[6];
unsigned int sensorBuffer[6][SENSOR_SAMPLES];

// --- PID constants ---
float Kp = 0.1;
float Ki = 0.0005;
float Kd = 0.8;

// --- PID variables ---
float P, I, D;
float error, lastError;
float PIDvalue;

// --- Speed settings ---
int baseSpeed = 160;
int maxSpeed = 220;

// --- Setup ---
void setup() {
  Serial.begin(9600);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  qtr.setTypeRC();
  // Adjust pin list based on your wiring
  qtr.setSensorPins((const uint8_t[]){A0, A1, A2, A3, A4, A5}, 6);
  qtr.setTimeout(1000);
  qtr.setEmitterPin(5);
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);

  delay(2000);
  Serial.println("Calibrating sensors...");
  calibrateSensors();
  delay(500);
  Serial.println("Calibration done.");
}

// --- Main Loop ---
void loop() {
  delay(50);
  qtr.read(sensorValues);

  smoothSensorValues();

  // Line position: 0 (far left) to 5000 (far right)
  int position = qtr.readLineBlack(sensorValues); 

  // Ideal center ≈ 2500
  error = 2500 - position;  // scaling for manageable PID range

  // --- PID calculations ---
  P = error;
  I += error;
  D = error - lastError;
  lastError = error;

  if (abs(error) < 30) error = 0;

  // optional: limit integral to avoid buildup
  I = constrain(I, -200, 200);

  PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);
  // PIDvalue = constrain(PIDvalue, -50, 50);

  // --- Speed control ---
  int leftSpeed  = baseSpeed - PIDvalue;
  int rightSpeed = baseSpeed + PIDvalue;

  leftSpeed  = constrain(leftSpeed, 0, maxSpeed);
  rightSpeed = constrain(rightSpeed, 0, maxSpeed);

  // --- Debugging info ---
  Serial.print("Pos: "); Serial.print(position);
  Serial.print("\tErr: "); Serial.print(error);
  Serial.print("\tL: "); Serial.print(leftSpeed);
  Serial.print("\tR: "); Serial.print(rightSpeed);
  Serial.print("\tPIDVAL: "); Serial.println(PIDvalue);

  // --- Drive motors ---
  leftMotor.drive(leftSpeed);
  rightMotor.drive(rightSpeed);
}

// --- Helper: motor stop ---
void stopMotors() {
  leftMotor.brake();
  rightMotor.brake();
}

// --- Helper: calibration ---
void calibrateSensors() {
  for (int i = 0; i < 120; i++) {
    qtr.calibrate();
    leftMotor.drive(-150);
    rightMotor.drive(150);
    delay(5);
  }
  stopMotors();
}

// --- Helper: smooth sensor readings ---
void smoothSensorValues() {
  for (int i = 0; i < 6; i++) {
    for (int j = SENSOR_SAMPLES - 1; j > 0; j--) {
      sensorBuffer[i][j] = sensorBuffer[i][j - 1];
    }
    sensorBuffer[i][0] = sensorValues[i];

    int sum = 0;
    for (int j = 0; j < SENSOR_SAMPLES; j++) {
      sum += sensorBuffer[i][j];
    }
    sensorValues[i] = sum / SENSOR_SAMPLES;
  }
}