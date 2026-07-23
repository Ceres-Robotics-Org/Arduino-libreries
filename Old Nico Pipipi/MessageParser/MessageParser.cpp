#include "MessageParser.h"
#include <string.h>

MessageType MessageParser::parseMessage(uint8_t* receivedData, int dataLength, void* parsedData) {
    uint8_t messageId = receivedData[0];
    switch (messageId) {
        case MESSAGE_ID_STEPPER_CONTROL: {
            if (dataLength != 17) return UNKNOWN;  // Updated data length
            StepperControlData* data = static_cast<StepperControlData*>(parsedData);
            int offset = 1;
            for (int i = 0; i < 4; i++) {
                memcpy(&data->angles[i], &receivedData[offset], sizeof(float));
                offset += 4;
            }
            return STEPPER_CONTROL;
        }
        case MESSAGE_ID_BLDC_CONTROL: {
            if (dataLength != 21) return UNKNOWN;
            BLDCControlData* data = static_cast<BLDCControlData*>(parsedData);
            int offset = 1;
            for (int i = 0; i < 4; i++) {
                memcpy(&data->velocities[i], &receivedData[offset], sizeof(float));
                offset += 4;
                data->directions[i] = receivedData[offset++];
            }
            return BLDC_CONTROL;
        }
        case MESSAGE_ID_LINEAR_CONTROL: {
            if (dataLength != 17) return UNKNOWN;
            LinearControlData* data = static_cast<LinearControlData*>(parsedData);
            int offset = 1;
            for (int i = 0; i < 4; i++) {
                memcpy(&data->positions[i], &receivedData[offset], sizeof(float));
                offset += 4;
            }
            return LINEAR_CONTROL;
        }
        default:
            return UNKNOWN;
    }
}

void MessageParser::prepareSensorData(uint8_t* txBuffer, const SensorData& sensorData) {
    txBuffer[0] = MESSAGE_ID_REQUEST_DATA;
    int offset = 1;

    // Copy BLDC velocities
    memcpy(&txBuffer[offset], sensorData.bldc_velocities, sizeof(sensorData.bldc_velocities));
    offset += sizeof(sensorData.bldc_velocities);

    // Copy BLDC currents
    memcpy(&txBuffer[offset], sensorData.bldc_currents, sizeof(sensorData.bldc_currents));
    offset += sizeof(sensorData.bldc_currents);

    // Copy sensor voltages
    memcpy(&txBuffer[offset], sensorData.sensor_voltages, sizeof(sensorData.sensor_voltages));
    offset += sizeof(sensorData.sensor_voltages);

    // Copy IMU data
    memcpy(&txBuffer[offset], sensorData.imu_data, sizeof(sensorData.imu_data));
    offset += sizeof(sensorData.imu_data);

    // Copy linear motor positions
    memcpy(&txBuffer[offset], sensorData.linear_positions, sizeof(sensorData.linear_positions));
    offset += sizeof(sensorData.linear_positions);
}

