#include <SPI.h>
#include "MessageParser.h"

// Pin Definitions
const int CS_PIN = 10;  // Chip Select pin for SPI
const int BUFFER_SIZE = 512;  // Adjust as needed

// Global Variables
uint8_t txBuffer[89];      // 1 Message ID + 88 bytes data
uint8_t rxBuffer[BUFFER_SIZE];
size_t expectedDataLength = 0;
bool dataReceived = false;

// Sensor Data to Send Back
SensorData sensorData;

void setup() {
    Serial.begin(115200);

    // SPI Setup
    pinMode(CS_PIN, INPUT_PULLUP);  // Set CS pin as input with pull-up resistor
    SPI.begin();

    // Initialize buffers
    memset(txBuffer, 0xFF, sizeof(txBuffer));
    memset(rxBuffer, 0x00, sizeof(rxBuffer));
}

void loop() {
    // Wait for the master to pull CS low and send data
    if (digitalRead(CS_PIN) == LOW) {
        // Receive the first byte (Message ID)
        uint8_t messageId = SPI.transfer(0x00);
        rxBuffer[0] = messageId;
        Serial.println(messageId);

        // Determine expected data length based on Message ID
        switch (messageId) {
            case MESSAGE_ID_STEPPER_CONTROL:
                expectedDataLength = 17;  // 1 ID + 4 floats (4 bytes each)
                break;
            case MESSAGE_ID_BLDC_CONTROL:
                expectedDataLength = 21;  // 1 ID + (4 floats + 4 bytes)
                break;
            case MESSAGE_ID_LINEAR_CONTROL:
                expectedDataLength = 17;  // 1 ID + 4 floats
                break;
            case MESSAGE_ID_REQUEST_DATA:
                expectedDataLength = 1;   // Only Message ID
                break;
            default:
                expectedDataLength = 1;   // Unknown message
                break;
        }

        // Read the rest of the message
        for (size_t i = 1; i < expectedDataLength; i++) {
            rxBuffer[i] = SPI.transfer(0x00);  // Send dummy byte and read incoming data
        }

        // Process the received data
        dataReceived = true;

        // If it's a data request, send back sensor data
        if (messageId == MESSAGE_ID_REQUEST_DATA) {
            // Prepare sensor data to send back
            MessageParser::prepareSensorData(txBuffer, sensorData);

            // Send the sensor data
            for (size_t i = 0; i < sizeof(txBuffer); i++) {
                SPI.transfer(txBuffer[i]);
            }
        } else {
            // Send back acknowledgment or dummy data
            SPI.transfer(0xAA);  // Example acknowledgment byte
        }

        // Print received data for debugging
        Serial.print("Received Message ID: 0x");
        Serial.println(messageId, HEX);
    }

    // Process received data outside of the CS low condition
    if (dataReceived) {
        dataReceived = false;

        MessageType messageType = UNKNOWN;
        uint8_t tempData[sizeof(BLDCControlData)];

        messageType = MessageParser::parseMessage(rxBuffer, expectedDataLength, tempData);

        switch (messageType) {
            case STEPPER_CONTROL: {
                StepperControlData* data = (StepperControlData*)tempData;
                handleStepperControl(*data);
                break;
            }
            case BLDC_CONTROL: {
                BLDCControlData* data = (BLDCControlData*)tempData;
                handleBLDCControl(*data);
                break;
            }
            case LINEAR_CONTROL: {
                LinearControlData* data = (LinearControlData*)tempData;
                handleLinearControl(*data);
                break;
            }
            default:
                Serial.println("Unknown message received.");
                break;
        }
    }

    // Update sensor data for demonstration
    updateSensorData();

    delay(10);  // Adjust delay as needed
}

// Handler Functions
void handleStepperControl(const StepperControlData& data) {
    // Implement stepper motor control logic here
    Serial.println("Stepper Control Data Received:");
    for (int i = 0; i < 4; i++) {
        Serial.print("Motor ");
        Serial.print(i + 1);
        Serial.print(": Angle = ");
        Serial.println(data.angles[i]);
    }
}

void handleBLDCControl(const BLDCControlData& data) {
    // Implement BLDC motor control logic here
    Serial.println("BLDC Control Data Received:");
    for (int i = 0; i < 4; i++) {
        Serial.print("Motor ");
        Serial.print(i + 1);
        Serial.print(": Velocity = ");
        Serial.print(data.velocities[i]);
        Serial.print(", Direction = ");
        Serial.println(data.directions[i]);
    }
}

void handleLinearControl(const LinearControlData& data) {
    // Implement linear motor control logic here
    Serial.println("Linear Control Data Received:");
    for (int i = 0; i < 4; i++) {
        Serial.print("Motor ");
        Serial.print(i + 1);
        Serial.print(": Position = ");
        Serial.println(data.positions[i]);
    }
}

void updateSensorData() {
    // Update sensor data for demonstration purposes
    for (int i = 0; i < 4; i++) {
        sensorData.bldc_velocities[i] += 0.1f;
        sensorData.bldc_currents[i] += 0.05f;
        sensorData.sensor_voltages[i] = analogRead(A0 + i) * (3.3f / 1023.0f);
        sensorData.linear_positions[i] += 0.2f;
    }
    // Update IMU data
    for (int i = 0; i < 6; i++) {
        sensorData.imu_data[i] += 0.1f;
    }
}
