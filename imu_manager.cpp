#include "imu_manager.h"

IMUManager::IMUManager() {
    mpuReady = false;
    compassReady = false;
    fusedHeading = 0.0;
    gyroZ_bias = 0.0;
    for (int i = 0; i < 5; i++) {
        lockedAngles[i] = -1.0;
    }
}

bool IMUManager::begin() {
    bool success = true;

    // MPU6050
    if (mpu.begin(0x68, &Wire)) {
        mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
        mpu.setGyroRange(MPU6050_RANGE_250_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
        mpuReady = true;
        Serial.println("✅ MPU6050 Ready");
        calibrateGyro();
    } else {
        Serial.println("❌ MPU6050 FAILED!");
        success = false;
    }

    // QMC5883L
    compass.init();
    compass.setSmoothing(10, true);
    compassReady = true;
    Serial.println("✅ QMC5883L Ready");

    // Load saved angles
    loadAngles();

    return success;
}

void IMUManager::calibrateGyro() {
    Serial.println("🧪 Calibrating Gyro...");
    float sum = 0;
    for (int i = 0; i < 100; i++) {
        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);
        sum += g.gyro.z * 57.2958;
        delay(10);
    }
    gyroZ_bias = sum / 100.0;
    Serial.print("✅ Gyro Bias: "); Serial.println(gyroZ_bias);
}

void IMUManager::update() {
    float gyroZ = 0.0;
    
    if (mpuReady) {
        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);
        gyroZ = (g.gyro.z * 57.2958) - gyroZ_bias;
        
        if (abs(gyroZ) < 0.2) gyroZ = 0; 
    }

    float dt = 0.05; // Assuming 50ms loop
    fusedHeading += (gyroZ * dt);

    if (compassReady) {
        compass.read();
        float magHeading = compass.getAzimuth();
        // Circular interpolation to handle 0/360 boundary safely
        float diff = magHeading - fusedHeading;
        if (diff > 180) diff -= 360;
        if (diff < -180) diff += 360;
        fusedHeading += 0.02 * diff;
    }

    if (fusedHeading < 0) fusedHeading += 360.0;
    if (fusedHeading >= 360) fusedHeading -= 360.0;
}

float IMUManager::getHeading() {
    return fusedHeading;
}

void IMUManager::loadAngles() {
    preferences.begin("angles", false);
    for (int i = 0; i < 5; i++) {
        String key = "ang" + String(i);
        lockedAngles[i] = preferences.getFloat(key.c_str(), -1.0);
        Serial.print("Loaded Angle "); Serial.print(i); Serial.print(": "); Serial.println(lockedAngles[i]);
    }
    preferences.end();
}

void IMUManager::saveAngle(int index) {
    if (index >= 0 && index < 5) {
        lockedAngles[index] = fusedHeading;
        preferences.begin("angles", false);
        String key = "ang" + String(index);
        preferences.putFloat(key.c_str(), fusedHeading);
        preferences.end();
        Serial.print("🔒 Saved Angle "); Serial.print(index); Serial.print(" -> "); Serial.println(fusedHeading);
    }
}

float IMUManager::getSavedAngle(int index) {
    if (index >= 0 && index < 5) {
        return lockedAngles[index];
    }
    return -1.0;
}

float IMUManager::getClosestLockedAngle() {
    float closestAngle = -1.0;
    float minDiff = 360.0;

    for (int i = 0; i < 5; i++) {
        if (lockedAngles[i] >= 0) { // Valid angle
            float diff = abs(fusedHeading - lockedAngles[i]);
            if (diff > 180) diff = 360 - diff;
            
            if (diff < minDiff) {
                minDiff = diff;
                closestAngle = lockedAngles[i];
            }
        }
    }
    return closestAngle;
}
