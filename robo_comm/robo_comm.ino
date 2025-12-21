#include "BluetoothSerial.h"
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_VL53L0X.h"
#include <TinyGPS++.h>

BluetoothSerial SerialBT;

// --- 1. MOTOR PINS (Aapke Existing) ---
const int ENA = 27; const int IN1 = 33; const int IN2 = 25;
const int ENB = 14; const int IN3 = 4;  const int IN4 = 13;
const int motorSpeed = 255; 

// --- 2. SENSOR PINS & OBJECTS ---

// A. Ultrasonic (Front)
const int TRIG_PIN = 5;
const int ECHO_PIN = 18;

// B. I2C Sensors (MPU + ToF at GPIO 21 SDA, 22 SCL)
Adafruit_MPU6050 mpu;
Adafruit_VL53L0X lox = Adafruit_VL53L0X();

// C. GPS Module (Neo 6M at GPIO 16/17)
// Note: ESP32 RX = 16, TX = 17. 
// Wiring: GPS TX -> ESP32 16, GPS RX -> ESP32 17
static const int RXPin = 16;
static const int TXPin = 17;
static const uint32_t GPSBaud = 9600;
TinyGPSPlus gps;
HardwareSerial SerialGPS(2); // Using Hardware Serial 2

// --- TIMERS ---
unsigned long lastTime = 0;
const int timerDelay = 500; // Har 0.5 sec baad reading dikhaye

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_Robot_Pro"); 

  // --- MOTOR SETUP ---
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopRobot();

  // --- ULTRASONIC SETUP ---
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // --- GPS SETUP ---
  SerialGPS.begin(GPSBaud, SERIAL_8N1, RXPin, TXPin);
  Serial.println("GPS Serial Started...");

  // --- I2C SENSORS SETUP (MPU + ToF) ---
  Wire.begin(21, 22); // Explicitly defining SDA, SCL

  // 1. Initialize MPU6050
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
  } else {
    Serial.println("MPU6050 Found!");
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  // 2. Initialize ToF (VL53L0X)
  if (!lox.begin()) {
    Serial.println(F("Failed to boot VL53L0X"));
  } else {
    Serial.println(F("VL53L0X (ToF) Online!"));
  }
}

void loop() {
  // --- PART A: GPS ENCODING (Must run fast) ---
  while (SerialGPS.available() > 0) {
    gps.encode(SerialGPS.read());
  }

  // --- PART B: BLUETOOTH MOTORS ---
  if (SerialBT.available()) {
    char command = SerialBT.read();
    if (command == 'F') moveForward();
    else if (command == 'B') moveBackward();
    else if (command == 'L') moveLeft();
    else if (command == 'R') moveRight();
    else if (command == 'S') stopRobot();
  }

  // --- PART C: SENSOR REPORTING (Every 500ms) ---
  if ((millis() - lastTime) > timerDelay) {
    printSensorData();
    lastTime = millis();
  }
}

// --- FUNCTION TO READ & PRINT SENSORS ---
// ESP32 Code ke end mein jayen aur purane 'printSensorData' ko is se badal dein

void printSensorData() {
  // 1. Get Distance
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout
  int distance = (duration == 0) ? 100 : (duration * 0.034 / 2);

  // 2. Get Heading (Gyro)
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float heading = g.gyro.z; // Z axis rotation

  // --- SEND TO BLUETOOTH (APP) ---
  // Format: "D:120#H:-0.50"
  // Is format ko App easily tod (split) sakti hai
  
  SerialBT.print("D:");
  SerialBT.print(distance);
  SerialBT.print("#H:");
  SerialBT.println(heading);
  
  // Debugging ke liye USB par bhi dikhaye
  Serial.print("Sending BT: D:"); Serial.print(distance); Serial.print(" H:"); Serial.println(heading);
}

// --- MOTOR FUNCTIONS ---
void moveForward() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); analogWrite(ENA, motorSpeed);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); analogWrite(ENB, motorSpeed);
}
void moveBackward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, motorSpeed);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, motorSpeed);
}
void moveLeft() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, motorSpeed);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); analogWrite(ENB, motorSpeed);
}
void moveRight() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); analogWrite(ENA, motorSpeed);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, motorSpeed);
}
void stopRobot() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
}