#ifndef ODRIVE_MANAGER_H
#define ODRIVE_MANAGER_H

#include <FlexCAN_T4.h>
#undef CAN_ERROR_BUS_OFF      // avoid collision with ODriveEnums

#include "ODriveCAN.h"
#include "ODriveFlexCAN.hpp"

constexpr int    NUM_MDRIVES = 4;
constexpr int    NUM_ADRIVES = 2;
constexpr int    NUM_DRIVES = 6;
constexpr uint32_t CAN_BAUD = 250000;
constexpr uint8_t  NODE_IDS[NUM_DRIVES] = { 0, 1, 2 , 3, 4, 5};

// core setup / loop helpers
bool  initOdriveCAN();
void  waitForHeartbeats();
void  enableClosedLoop();
void  pumpCan();

// telemetry
void  printBusVoltageCurrent();    // once/sec
void  getOdriveData();

// motion
void moveMDrives(float velocity[4]);
void moveADrives(float position[2]);

// Data
struct MotorData {
    float vol, curr, pos, vel, error;
};
extern MotorData motorsInfo[6];

float roundToDecimals(float value, int decimals);

#endif // ODRIVE_MANAGER_H
