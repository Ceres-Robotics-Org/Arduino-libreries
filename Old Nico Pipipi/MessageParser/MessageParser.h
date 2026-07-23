#ifndef MESSAGE_PARSER_H
#define MESSAGE_PARSER_H

#include <Arduino.h>

// Message IDs
#define MESSAGE_ID_STEPPER_CONTROL 0x01
#define MESSAGE_ID_BLDC_CONTROL    0x02
#define MESSAGE_ID_LINEAR_CONTROL  0x03
#define MESSAGE_ID_REQUEST_DATA    0x10

// Data Structures for Parsed Data
struct StepperControlData {
    float angles[4];
};

struct BLDCControlData {
    float velocities[4];
    uint8_t directions[4];
};

struct LinearControlData {
    float positions[4];
};

struct SensorData {
    float bldc_velocities[4];
    float bldc_currents[4];
    float sensor_voltages[4];
    float imu_data[6];           // Acceleration XYZ, Gyro XYZ
    float linear_positions[4];
};

// Enum for Message Types
enum MessageType {
    STEPPER_CONTROL,
    BLDC_CONTROL,
    LINEAR_CONTROL,
    REQUEST_DATA,
    UNKNOWN
};

class MessageParser {
public:
    static MessageType parseMessage(uint8_t* receivedData, int dataLength, void* parsedData);
    static void prepareSensorData(uint8_t* txBuffer, const SensorData& sensorData);
};

#endif

