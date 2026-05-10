#ifndef IMU_MANAGER_H
#define IMU_MANAGER_H

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <QMC5883LCompass.h>
#include <Preferences.h>

class IMUManager {
public:
    IMUManager();
    
    bool begin();
    void update();
    
    float getHeading();
    
    // NVS Storage Functions
    void saveAngle(int index);
    float getSavedAngle(int index);
    float getClosestLockedAngle();

private:
    Adafruit_MPU6050 mpu;
    QMC5883LCompass compass;
    Preferences preferences;

    bool mpuReady;
    bool compassReady;

    float fusedHeading;
    float gyroZ_bias;

    float lockedAngles[5];
    
    void calibrateGyro();
    void loadAngles();
};

#endif // IMU_MANAGER_H
