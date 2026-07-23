// SensorManager.h
#ifndef SENSORMANAGER_H
#define SENSORMANAGER_H

#include <Arduino.h>
#include <ModbusMaster.h> // For Lidars
#include <Wire.h>         // For I2C general
#include <SparkFun_u-blox_GNSS_Arduino_Library.h> // For GPS
#include "OdrivesManager.h"

// AltIMU Includes
#include <Adafruit_LIS3MDL.h>
#include <Adafruit_LSM6DS33.h>
#include <Adafruit_Sensor.h>
#include <math.h>


// --- Modbus (Lidar) Configuration ---
#define NUM_SENSORS     3
extern ModbusMaster    masters[NUM_SENSORS];
extern HardwareSerial* sensorSerials[NUM_SENSORS];
extern bool            isConnected[NUM_SENSORS];
extern uint16_t        timeout_count[NUM_SENSORS];

void initSensors();
void processSensors();

// --- GPS Configuration ---
#define UBLOX_I2C_ADDR  0x42
extern SFE_UBLOX_GNSS myGNSS;
void initGPS();
void processGPS();

// --- AltIMU Configuration ---
extern Adafruit_LIS3MDL altimu_lis3mdl;
extern Adafruit_LSM6DS33 altimu_lsm6ds33;

// AltIMU Calibration Values (to be defined in SensorManager.cpp)
extern float altimu_mag_offset_x;
extern float altimu_mag_offset_y;
extern float altimu_mag_offset_z;
extern float altimu_mag_scale_x;
extern float altimu_mag_scale_y;
extern float altimu_mag_scale_z;
extern float altimu_accel_offset_x;
extern float altimu_accel_offset_y;
extern float altimu_accel_offset_z;
extern float altimu_magnetic_declination_radians;

struct SensorData {
    float lat, lon, alt, heading;
    bool updated;
};

extern SensorData Sensors;

void initAltIMU();
void processAltIMU(); // This function will calculate and print the heading

#endif // SENSORMANAGER_H