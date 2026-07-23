#include <Rover.h>
#include <FlexCAN_T4.h>
#include <Arduino.h>

// Instantiate Rover object
Rover rover;

// Initialize CAN bus
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> Can1;

// Define CAN IDs
#define START_FRAME_ID_JETSON 0x210
#define DATA_FRAME_ID_JETSON  0x211
#define END_FRAME_ID_JETSON   0x212

#define FEEDBACK_FRAME_ID_JETSON 0x220

// Message Type Identifiers
#define STEPPERS_ANGLES_ID 0x01
#define ODRIVES_POS_ID     0x02
#define LINEARS_POS_ID     0x03

// Buffer to store received floats
#define MAX_FLOATS 8  // Increased to handle both steppers and linear motors

float receivedNumbers[MAX_FLOATS];
size_t receivedFloats = 0;
uint8_t currentMessageType = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; } // Wait for Serial Monitor

  // Initialize CAN bus
  Can1.begin();
  Can1.setBaudRate(500000); // Set bitrate to 500 kbps
  Can1.setMaxMB(16);        // Set number of message buffers

  Serial.println("Teensy CAN Bus - Send and Receive Floats");

  // Initialize Rover (steppers and linear motors)
  rover.begin();
}

void loop() {
  // Continuously receive messages
  receiveFloatList();

  // Continuously update linear motors' movement
  rover.move_lin_motors();
  rover.move_steppers();

  // Small delay to prevent overwhelming the loop
  
}

void sendFeedback(uint8_t messageType) {
  CAN_message_t feedbackMsg;
  feedbackMsg.id = FEEDBACK_FRAME_ID_JETSON;
  feedbackMsg.len = 1;
  feedbackMsg.buf[0] = messageType; // Echo back the message type
  Can1.write(feedbackMsg);

  Serial.print("Teensy Sent Feedback for Message Type ID: ");
  Serial.println(messageType, HEX);
}

void receiveFloatList() {
  CAN_message_t msg;
  while (Can1.read(msg)) {
    if (msg.id == START_FRAME_ID_JETSON && msg.buf[0] >= STEPPERS_ANGLES_ID && msg.buf[0] <= LINEARS_POS_ID) {
      // Start Frame received
      currentMessageType = msg.buf[0];
      receivedFloats = 0;
      Serial.print("Teensy Received Start Frame from Jetson for ");
      switch (currentMessageType) {
        case STEPPERS_ANGLES_ID:
          Serial.println("steppers_angles");
          break;
        case ODRIVES_POS_ID:
          Serial.println("odrives_pos");
          break;
        case LINEARS_POS_ID:
          Serial.println("linears_pos");
          break;
        default:
          Serial.println("Unknown Type");
          break;
      }
    }
    else if (msg.id == DATA_FRAME_ID_JETSON && currentMessageType != 0) {
      // Data Frame received
      uint8_t frameNumber = msg.buf[0];
      size_t dataLen = msg.len - 1; // Exclude frame number

      if (dataLen == 4 && receivedFloats < MAX_FLOATS) {
        // Extract one float
        float number;
        memcpy(&number, &msg.buf[1], sizeof(float));
        receivedNumbers[receivedFloats++] = number;

        Serial.print("Teensy Received Data Frame ");
        Serial.print(frameNumber);
        Serial.print(": ");
        for (int i = 1; i < msg.len; i++) {
          Serial.print("0x");
          if (msg.buf[i] < 16) Serial.print("0"); // For single hex digits
          Serial.print(msg.buf[i], HEX);
          Serial.print(" ");
        }
        Serial.println();
        Serial.print("Total Received Floats: ");
        Serial.println(receivedFloats);
      }
      else {
        Serial.println("Incomplete float data received");
      }
    }
    else if (msg.id == END_FRAME_ID_JETSON && currentMessageType != 0) {
      // End Frame received
      Serial.print("Teensy Received End Frame from Jetson for ");
      switch (currentMessageType) {
        case STEPPERS_ANGLES_ID:
          Serial.println("steppers_angles");
          break;
        case ODRIVES_POS_ID:
          Serial.println("odrives_pos");
          break;
        case LINEARS_POS_ID:
          Serial.println("linears_pos");
          break;
        default:
          Serial.println("Unknown Type");
          break;
      }

      // Handle based on message type
      if (currentMessageType == STEPPERS_ANGLES_ID && receivedFloats == 4) {
        Serial.println("Teensy Received list of floats for Steppers from Jetson:");
        for (size_t i = 0; i < 4; i++) {
          Serial.print("Float ");
          Serial.print(i);
          Serial.print(": ");
          Serial.println(receivedNumbers[i], 6); // 6 decimal places
        }
        rover.set_pos_dir_steppers(&receivedNumbers[0]);
        // Send feedback to Jetson
        sendFeedback(currentMessageType);
      }
      else if (currentMessageType == LINEARS_POS_ID && receivedFloats == 4) {
        Serial.println("Teensy Received list of floats for Linear Motors from Jetson:");
        for (size_t i = 0; i < 4; i++) {
          Serial.print("Float ");
          Serial.print(i);
          Serial.print(": ");
          Serial.println(receivedNumbers[i], 6); // 6 decimal places
        }
        rover.set_pos_lin_motors(&receivedNumbers[0]);
        // Feedback sent after moving linear motors
        sendFeedback(currentMessageType);
      }
      else if (currentMessageType == ODRIVES_POS_ID && receivedFloats == 4) {
        // Handle ODrives positions if applicable
        Serial.println("Teensy Received list of floats for ODrives from Jetson:");
        for (size_t i = 0; i < 4; i++) {
          Serial.print("Float ");
          Serial.print(i);
          Serial.print(": ");
          Serial.println(receivedNumbers[i], 6); // 6 decimal places
        }
        // Implement ODrives position setting and moving here
        // ...
        sendFeedback(currentMessageType);
      }
      else {
        Serial.println("Error: Incomplete or unknown data received");
      }

      // Reset for next message
      currentMessageType = 0;
      receivedFloats = 0;
    }
  }
}
