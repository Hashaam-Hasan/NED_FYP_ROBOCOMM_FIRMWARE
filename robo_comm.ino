// ================= ROBOGUIDE ESP32 FIRMWARE =================
// Full Sensor Suite: MPU6050 + QMC5883L + VL53L0X + IR + Encoder
// Bluetooth Serial Mode + Hybrid Navigation Engine (Time+Pulse)
// ============================================================

#include "BluetoothSerial.h"
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "imu_manager.h"

BluetoothSerial SerialBT;

// ==========================================
// PIN MAP
// ==========================================
// I2C Bus:  SDA=21, SCL=22 (MPU6050 + QMC5883L + VL53L0X)
// Encoder:  GPIO 36
// IR Front: GPIO 32
// IR Back:  GPIO 26
// Motors L: ENA=27, IN1=33, IN2=25
// Motors R: ENB=14, IN3=4,  IN4=13
// LED:      GPIO 2

// --- BLUETOOTH ---
bool isAppConnected = false;
unsigned long lastHeartbeat = 0;
unsigned long lastHeartbeatSent = 0;

// --- NAVIGATION & BYPASS STATE ---
enum BypassState { NONE, TURN1, SIDE1, TURN2, FORWARD, TURN3, SIDE2, TURN4, RESUME };
BypassState bypassState = NONE;

// --- SYSTEM STATE ---
enum SystemState { IDLE, CALIBRATION, TRAINING, NAVIGATING, LOCKED };
SystemState currentState = IDLE;

// --- MOVEMENT STATE ---
char currentDirection = 'S'; // 'S'=Stop, 'F'=Forward, 'B'=Backward, 'L'=Left, 'W'=Right
long targetPulses = 0;
unsigned long targetTimeMs = 0;
unsigned long segmentStartTime = 0;
float targetHeading = 0.0;
int yoloDistance = 9999;
unsigned long blockedStartTime = 0;
bool isBlocked = false;
unsigned long bypassStartTime = 0; // For time-based bypass
unsigned long preBypassElapsedTime = 0; // To pause main navigation timer during bypass

// --- SPEED CONTROL ---
int baseSpeed = 180; // Slowest possible for precision
int trainingSpeed = 180; // Matched to baseSpeed for accurate time-based tracking
int currentSpeed = 0; // Starts at 0 for soft-start
unsigned long motorStartTime = 0; // For soft-start ramping
float Kp_heading = 6.0;   // Hard Re-align logic
float Ki_heading = 0.3;   // Increased to overcome alignment issues
float headingIntegral = 0.0;
float maxIntegral = 60.0; // Slightly higher cap

// --- ENCODER ---
const int ENC_FL = 36;
volatile long pulseCount = 0;
void IRAM_ATTR countPulse() { 
  // Encoder broken/disabled. Moving to Time-based logic.
}

// --- MOTOR PINS ---
const int ENA = 27, IN1 = 33, IN2 = 25;
const int ENB = 14, IN3 = 4,  IN4 = 13;

// --- IR OBSTACLE SENSORS ---
const int IR_FRONT = 32;  // LOW = object detected
const int IR_BACK  = 26;  // LOW = object detected

// --- STATUS LED ---
const int LED_PIN = 2;

// --- I2C SENSORS ---
Adafruit_VL53L0X tof = Adafruit_VL53L0X();
IMUManager imu;

// --- SENSOR DATA ---
float fusedHeading = 0.0;      
int tofDistance = 9999;         // ToF distance in mm
bool irFrontBlocked = false;
bool irBackBlocked = false;

// --- SENSOR FLAGS ---
bool tofReady = false;

// --- TIMING ---
unsigned long lastSensorRead = 0;
unsigned long lastTelemetry = 0;

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n====== ROBOGUIDE BOOT ======");

  // 1. LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // 2. Bluetooth
  SerialBT.begin("RoboGuide_CIS"); // Bluetooth device name
  Serial.println("\n✅ Bluetooth Started! Ready to pair.");
  digitalWrite(LED_PIN, HIGH);

  // 3. I2C Bus
  Wire.begin(21, 22);
  Wire.setClock(400000); // 400kHz Fast Mode
  Serial.println("🔌 I2C Bus Started (SDA:21 SCL:22)");

  // 4. IMU Manager (MPU6050 + Compass + NVS)
  if (imu.begin()) {
    Serial.println("✅ IMU Manager Ready");
  } else {
    Serial.println("❌ IMU Manager Init Failed!");
  }

  // 6. VL53L0X (ToF Laser) — Address 0x29
  if (tof.begin()) {
    tofReady = true;
    Serial.println("✅ VL53L0X Ready (ToF)");
  } else {
    Serial.println("❌ VL53L0X FAILED — Check wiring!");
  }

  // 7. IR Obstacle Sensors
  pinMode(IR_FRONT, INPUT);
  pinMode(IR_BACK, INPUT);
  Serial.println("✅ IR Sensors Ready (Front:32, Back:26)");

  // 8. Encoder
  pinMode(ENC_FL, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_FL), countPulse, RISING);
  Serial.println("✅ Encoder Ready (GPIO 36)");

  // 9. Motors
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();



  Serial.println("====== SYSTEM READY ======\n");
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  // 1. Process Bluetooth commands
  checkBluetooth();

  // 2. Read all sensors every 50ms
  if (millis() - lastSensorRead >= 50) {
    readAllSensors();
    lastSensorRead = millis();
  }

  // 3. Navigation Engine & Obstacle Check (CRITICAL LOOP)
  if (currentState == NAVIGATING) {
    executeNavigation();
  } else if (currentState == TRAINING && currentDirection == 'F') {
    executeTrainingMovement();
  } else {
    checkSafety(); // Standard safety for manual control
  }

  // 4. Send telemetry to app
  if (isAppConnected) {
    if (currentState == TRAINING) {
      if (millis() - lastTelemetry >= 100) { // Fast 100ms for training heading detection
        sendTrainingTelemetry();
        lastTelemetry = millis();
      }
    } else if (millis() - lastTelemetry >= 200) {
      if (currentState == CALIBRATION) {
        sendPulsesToApp();   // Calibration: pulse-only (fast)
      } else {
        sendTelemetry();     // Normal: full sensor packet
      }
      lastTelemetry = millis();
    }
  }

  // 5. Bluetooth connection status check
  static unsigned long lastBtCheck = 0;
  if (millis() - lastBtCheck > 2000) {
    if (!SerialBT.hasClient()) {
      if (isAppConnected) {
        Serial.println("⚠️ Bluetooth Disconnected!");
        stopMotors();
        currentState = IDLE;
      }
      isAppConnected = false;
    } else {
      isAppConnected = true;
    }
    lastBtCheck = millis();
  }

  // 6. Heartbeat watchdog
  checkConnection();

  // 7. Outgoing Heartbeat (keep app alive)
  if (isAppConnected && (millis() - lastHeartbeatSent >= 1000)) {
    SerialBT.println("H:OK");
    lastHeartbeatSent = millis();
  }

  // 8. Status LED
  updateLED();
}

// ==========================================
// SENSOR READING
// ==========================================
void readAllSensors() {
  // --- IMU Update ---
  imu.update();
  fusedHeading = imu.getHeading();

  // --- VL53L0X (ToF Distance) ---
  if (tofReady) {
    VL53L0X_RangingMeasurementData_t measure;
    tof.rangingTest(&measure, false);
    if (measure.RangeStatus != 4 && measure.RangeMilliMeter > 0) {
      tofDistance = measure.RangeMilliMeter;
    } else {
      tofDistance = 9999;
    }
  }

  // --- IR Sensors (Digital) ---
  // Disabled as per request
  irFrontBlocked = false;
  irBackBlocked = false;
}

// ==========================================
// SAFETY LOGIC (Module 4)
// ==========================================
void checkSafety() {
  // Obstacle detection disabled as per request
  return;
}

// ==========================================
// BLUETOOTH COMMAND HANDLER
// ==========================================
void checkBluetooth() {
  if (SerialBT.available()) {
    String data = SerialBT.readStringUntil('\n');
    data.trim();
    if (data.length() == 0) return;

    char cmd = data.charAt(0);

    // --- YOLO DATA ---
    if (cmd == 'Y') {
      int hashIdx = data.indexOf('#');
      if (hashIdx > 0) {
        yoloDistance = data.substring(2, hashIdx).toInt(); // Skip "Y:"
      }
      return; 
    }

    lastHeartbeat = millis();

    // --- COMMAND PROCESSING ---
    switch (cmd) {
      case 'H':
        sendAck();
        break;

      case 'L': // Timed Turn OR Lock Angle
        if (data.indexOf(':') > 0) {
          String val = data.substring(data.indexOf(':') + 1);
          int valInt = val.toInt();
          
          if (valInt < 10) { 
             // Lock Angle (L:0 to L:9)
             imu.saveAngle(valInt);
             Serial.print("🔒 Angle Saved to Index: "); Serial.println(valInt);
             sendAck();
          } else {
             // Timed Turn (L:950+)
             targetTimeMs = valInt;
             currentState = NAVIGATING;
             currentDirection = 'L';
             segmentStartTime = millis();
             handleMovement('L');
             Serial.print("🔄 Executing Timed LEFT: "); Serial.println(targetTimeMs);
             sendAck();
          }
        } else {
          handleMovement('L');
          sendAck();
        }
        break;

      case 'W': // Timed Turn OR Right
        if (data.indexOf(':') > 0) {
          int valInt = data.substring(2).toInt();
          if (valInt >= 100) {
             targetTimeMs = valInt;
             currentState = NAVIGATING;
             currentDirection = 'W';
             segmentStartTime = millis();
             handleMovement('W');
             Serial.print("🔄 Executing Timed RIGHT: "); Serial.println(targetTimeMs);
             sendAck();
          }
        } else {
          handleMovement('W');
          sendAck();
        }
        break;

      case 'V': // Timed Forward
        currentState = NAVIGATING; 
        currentDirection = 'F';
        segmentStartTime = millis();
        if (data.indexOf(':') > 0) {
          targetTimeMs = data.substring(2).toInt();
          Serial.print("🚀 Executing Timed FORWARD: "); Serial.println(targetTimeMs);
        } else {
          targetTimeMs = 4294967295; 
        }
        motorStartTime = millis();
        currentSpeed = baseSpeed;
        sendAck();
        break;

      case 'A': // Lock Angle (Format: A:<heading>)
        if (data.indexOf(':') > 0) {
          targetHeading = data.substring(2).toFloat();
          Serial.print("🔒 Training Angle Locked: "); Serial.println(targetHeading);
        }
        sendAck();
        break;

      case 'U': // Unlock Angle
        targetHeading = -1.0;
        Serial.println("🔓 Training Angle Unlocked");
        sendAck();
        break;

      case 'C':
        currentState = CALIBRATION;
        pulseCount = 0;
        sendAck();
        Serial.println("📐 Mode: CALIBRATION");
        break;

      case 'G': // Go! Start Navigation (Format: G:<pulses>#T:<time>#H:<heading>)
        currentState = NAVIGATING;
        bypassState = NONE;
        pulseCount = 0;
        segmentStartTime = millis();
        isBlocked = false;
        blockedStartTime = 0;
        motorStartTime = millis(); // For soft-start
        currentSpeed = 120; // Start soft
        parseNavigationCommand(data);
        sendAck();
        Serial.println("🚀 Mode: NAVIGATING");
        break;

      case 'T': // Enter Training Mode
        currentState = TRAINING;
        pulseCount = 0;
        stopMotors();
        currentDirection = 'S';
        targetHeading = -1.0; // Initially unlocked
        sendAck();
        Serial.println("🔴 Mode: TRAINING");
        break;

      case 'N': // Mark Node / Reset Segment
        if (currentState == TRAINING) {
          pulseCount = 0; // Reset for next segment
          sendAck();
          Serial.println("📍 Node Marked -> Resetting pulses");
        }
        break;

      case 'E': // Exit Training
        if (currentState == TRAINING) {
          currentState = IDLE;
          pulseCount = 0;
          sendAck();
          Serial.println("🟢 Exited Training -> IDLE");
        }
        break;

      case 'X':
        currentState = LOCKED;
        stopMotors();
        currentDirection = 'S';
        sendAck();
        Serial.println("🔒 System LOCKED");
        break;

      case 'R':
        currentState = IDLE;
        pulseCount = 0;
        stopMotors();
        currentDirection = 'S';
        sendAck();
        Serial.println("🔄 System RESET → IDLE");
        break;

      case 'O': // Obstacle Stop
        if (currentState == NAVIGATING) {
          isBlocked = true;
          blockedStartTime = millis();
          stopMotors();
          Serial.println("🛑 OBSTACLE STOP");
        }
        sendAck();
        break;

      case 'Z': // Slow down
        if (currentState == NAVIGATING) {
          currentSpeed = 120;
          baseSpeed = 120;
          Serial.println("⚠️ SLOWING DOWN");
        }
        sendAck();
        break;

      case 'K': // Clear / Go
        if (currentState == NAVIGATING) {
          if (isBlocked) {
            isBlocked = false;
            // Adjust segmentStartTime so the robot actually reaches its full destination
            segmentStartTime += (millis() - blockedStartTime);
            Serial.println("✅ OBSTACLE CLEAR. RESUMING.");
          }
          baseSpeed = 180;
          currentSpeed = 180;
        }
        sendAck();
        break;

      default:
        if (currentState != LOCKED) {
          handleMovement(cmd);
        }
        break;
    }
  }
}

// ==========================================
// MOVEMENT (with safety pre-check)
// ==========================================
void handleMovement(char cmd) {
  int speed = 200;

  switch (cmd) {
    case 'F':
      motorStartTime = millis(); // Reset for soft-start
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
      analogWrite(ENA, speed); analogWrite(ENB, speed);
      currentDirection = 'F';
      break;

    case 'B':
      motorStartTime = millis();
      digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
      digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
      analogWrite(ENA, speed); analogWrite(ENB, speed);
      currentDirection = 'B';
      break;

    case 'L':
      motorStartTime = millis();
      digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
      analogWrite(ENA, speed); analogWrite(ENB, speed);
      currentDirection = 'L';
      break;

    case 'W': // Right (clockWise — 'R' is Reset)
      motorStartTime = millis();
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
      analogWrite(ENA, speed); analogWrite(ENB, speed);
      currentDirection = 'W';
      break;

    case 'S':
      stopMotors();
      currentDirection = 'S';
      if (currentState == NAVIGATING) {
        currentState = IDLE; // Exit auto-forward PID
      }
      break;
    
    default:
      // Any other manual movement command should also exit NAVIGATING mode to avoid conflicts
      if (currentState == NAVIGATING) {
        currentState = IDLE;
      }
      break;
  }
}

// ==========================================
// NAVIGATION ENGINE (Module B, D, E)
// ==========================================
void executeNavigation() {
  if (bypassState != NONE) {
    executeBypass();
    return;
  }

  // --- TRIPLE-LAYER OBSTACLE CHECK ---
  // Obstacle detection disabled as per request
  bool closeObstacle = false;
  bool farObstacle = false;

  if (closeObstacle) {
    if (!isBlocked) {
      stopMotors();
      isBlocked = true;
      blockedStartTime = millis();
      sendTTS(2); // "Please move aside"
      Serial.println("🛑 CLOSE OBSTACLE: Stopped.");
    } else {
      if (millis() - blockedStartTime > 10000) {
        Serial.println("⏳ TIMEOUT: Initiating Bypass!");
        bypassState = TURN1;
        preBypassElapsedTime = millis() - segmentStartTime;
        isBlocked = false;
        sendTTS(3); // "Attempting bypass"
        return;
      }
    }
    return; // Do not proceed with movement
  } 
  
  if (isBlocked) {
    // Obstacle cleared!
    isBlocked = false;
    Serial.println("✅ Obstacle Cleared. Resuming.");
  }

  if (farObstacle) {
    currentSpeed = 120; // Slow down
    static unsigned long lastTTS1 = 0;
    if (millis() - lastTTS1 > 5000) { // Don't spam TTS
      sendTTS(1); // "Kindly make way"
      lastTTS1 = millis();
    }
  } else {
    currentSpeed = baseSpeed;
  }

  // --- PURE TIME-BASED MOVEMENT (No Sensor Feedback) ---
  unsigned long elapsedTime = millis() - segmentStartTime;
  
  if (elapsedTime >= targetTimeMs) {
    stopMotors();
    currentState = IDLE;
    sendNavEvent("DONE");
    return;
  }

  // Drive forward or turn at constant speed
  if (currentDirection == 'F') {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else if (currentDirection == 'L') {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else if (currentDirection == 'W') {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  }
  
  analogWrite(ENA, baseSpeed); 
  analogWrite(ENB, baseSpeed);
}

void parseNavigationCommand(String data) {
  // Format: "G:<pulses>#T:<time>#H:<heading>"
  int firstHash = data.indexOf('#');
  int secondHash = data.indexOf('#', firstHash + 1);
  
  if (firstHash > 0 && secondHash > 0) {
    String pStr = data.substring(2, firstHash); // Skip "G:"
    String tStr = data.substring(firstHash + 3, secondHash); // Skip "#T:"
    String hStr = data.substring(secondHash + 3); // Skip "#H:"
    targetPulses = pStr.toInt();
    targetTimeMs = tStr.toInt();
    targetHeading = hStr.toFloat();
  }
}

void sendNavEvent(String event) {
  SerialBT.println("NAV:" + event);
}

void sendTTS(int code) {
  SerialBT.print("TTS:");
  SerialBT.println(code);
}

// ==========================================
// TRAINING MOVEMENT (Manual without PID)
// ==========================================
void executeTrainingMovement() {
  // Safety check disabled as per request

  // Soft-Start Ramping
  if (millis() - motorStartTime < 800) { // Longer ramp for precision
    currentSpeed = map(millis() - motorStartTime, 0, 800, 120, trainingSpeed);
  } else {
    currentSpeed = trainingSpeed;
  }

  // Just move straight manually (no heading PID during training)
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, currentSpeed); 
  analogWrite(ENB, currentSpeed);
}

// ==========================================
// SQUARE BYPASS STATE MACHINE
// ==========================================
void executeBypass() {
  float error;
  int correction, leftSpeed, rightSpeed;
  
  // A simple time-based bypass box
  const unsigned long BYPASS_TIME_MS = 3000; // 3 seconds forward/side

  switch (bypassState) {
    case TURN1: // Turn 90° Right
      targetHeading += 90;
      if (targetHeading >= 360) targetHeading -= 360;
      bypassStartTime = millis(); // Reset timer
      bypassState = SIDE1;
      break;

    case SIDE1: // Move sideways for 3s
      error = targetHeading - fusedHeading;
      if (error > 180) error -= 360;
      if (error < -180) error += 360;
      
      if (millis() - bypassStartTime >= BYPASS_TIME_MS) {
        stopMotors();
        bypassState = TURN2;
      } else {
        correction = (int)(error * Kp_heading);
        leftSpeed = constrain(150 + correction, 0, 255);
        rightSpeed = constrain(150 - correction, 0, 255);
        digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
        digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
        analogWrite(ENA, leftSpeed); analogWrite(ENB, rightSpeed);
      }
      break;

    case TURN2: // Turn 90° Left (Parallel to original)
      targetHeading -= 90;
      if (targetHeading < 0) targetHeading += 360;
      bypassStartTime = millis();
      bypassState = FORWARD;
      break;

    case FORWARD: // Move forward for 2x bypass time
      error = targetHeading - fusedHeading;
      if (error > 180) error -= 360;
      if (error < -180) error += 360;

      if (millis() - bypassStartTime >= BYPASS_TIME_MS * 2) { 
        stopMotors();
        // Adjust the main navigation target time since we moved forward
        if (targetTimeMs > (BYPASS_TIME_MS * 2)) {
          targetTimeMs -= (BYPASS_TIME_MS * 2); 
        } else {
          targetTimeMs = 1; // Force immediate completion upon resume
        }
        bypassState = TURN3;
      } else {
        correction = (int)(error * Kp_heading);
        leftSpeed = constrain(150 + correction, 0, 255);
        rightSpeed = constrain(150 - correction, 0, 255);
        digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
        digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
        analogWrite(ENA, leftSpeed); analogWrite(ENB, rightSpeed);
      }
      break;

    case TURN3: // Turn 90° Left (Back toward path)
      targetHeading -= 90;
      if (targetHeading < 0) targetHeading += 360;
      bypassStartTime = millis();
      bypassState = SIDE2;
      break;

    case SIDE2: // Move back to path
      error = targetHeading - fusedHeading;
      if (error > 180) error -= 360;
      if (error < -180) error += 360;
      
      if (millis() - bypassStartTime >= BYPASS_TIME_MS) {
        stopMotors();
        bypassState = TURN4;
      } else {
        correction = (int)(error * Kp_heading);
        leftSpeed = constrain(150 + correction, 0, 255);
        rightSpeed = constrain(150 - correction, 0, 255);
        digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
        digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
        analogWrite(ENA, leftSpeed); analogWrite(ENB, rightSpeed);
      }
      break;

    case TURN4: // Turn 90° Right (Resume original heading)
      targetHeading += 90;
      if (targetHeading >= 360) targetHeading -= 360;
      // Adjust segmentStartTime so the main navigation timer resumes from where it left off
      segmentStartTime = millis() - preBypassElapsedTime;
      bypassState = RESUME;
      break;

    case RESUME:
      Serial.println("✅ Bypass Complete. Resuming Nav.");
      bypassState = NONE;
      break;

    default:
      bypassState = NONE;
      break;
  }
}

// ==========================================
// TELEMETRY (Sent to App via Bluetooth)
// ==========================================
// Format: T:<tof_mm>#H:<heading>#P:<pulses>#IF:<ir_front>#IB:<ir_back>
void sendTelemetry() {
  char packet[80];
  snprintf(packet, sizeof(packet),
    "T:%d#H:%.1f#P:%ld#IF:%d#IB:%d\n",
    tofDistance,
    fusedHeading,
    pulseCount,
    irFrontBlocked ? 0 : 1,  // 1=clear, 0=blocked
    irBackBlocked  ? 0 : 1
  );
  SerialBT.print(packet);
}

void sendPulsesToApp() {
  // Calibration mode: fast pulse-only updates
  char packet[40];
  snprintf(packet, sizeof(packet), "P:%ld#H:%.1f\n", pulseCount, fusedHeading);
  SerialBT.print(packet);
}

void sendTrainingTelemetry() {
  // Training mode: Pulses + Heading (TR: format)
  char packet[40];
  snprintf(packet, sizeof(packet), "TR:%ld#H:%.1f\n", pulseCount, fusedHeading);
  SerialBT.print(packet);
}

void sendAck() {
  SerialBT.println("A:OK");
}

// ==========================================
// CONNECTION WATCHDOG
// ==========================================
void checkConnection() {
  if (millis() - lastHeartbeat > 2000) {
    if (isAppConnected) {
      Serial.println("⚠️ App Disconnected (No heartbeat)");
      isAppConnected = false;
      if (currentState != LOCKED) {
        stopMotors();
        currentDirection = 'S';
        currentState = IDLE;
      }
    }
  }
}

// ==========================================
// MOTOR CONTROL
// ==========================================
void stopMotors() {
  // 1. HARD BRAKE: Short motor terminals to stop instantly
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255); analogWrite(ENB, 255);
  
  // Hold the brake for 100ms to kill all momentum
  delay(100); 
  
  // 2. COAST: Release the brake to prevent L298N overheating
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
}



// ==========================================
// STATUS LED
// ==========================================
void updateLED() {
  static unsigned long lastBlink = 0;

  if (isAppConnected) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    // Blinking means waiting for Bluetooth connection
    if (millis() - lastBlink > 1000) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      lastBlink = millis();
    }
  }
}