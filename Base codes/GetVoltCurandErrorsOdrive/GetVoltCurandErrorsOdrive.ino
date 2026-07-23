#include <Arduino.h>
#include "ODriveCAN.h"

// Teensy 4.1 built-in CAN library
#include <FlexCAN_T4.h>
#include "ODriveFlexCAN.hpp"

// ---------------------------------------------------------------------------
//    CONFIGURATION
// ---------------------------------------------------------------------------

// Use the same CAN baud rate as on your ODrive:
#define CAN_BAUDRATE 250000

// Set this to the same Node ID you have on your ODrive
#define ODRV_NODE_ID 0

// ---------------------------------------------------------------------------
//    CAN INTERFACE SETUP (Teensy FlexCAN_T4)
// ---------------------------------------------------------------------------

FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can_intf;

// Our single ODrive on the bus:
ODriveCAN odrv(wrap_can_intf(can_intf), ODRV_NODE_ID);

// ---------------------------------------------------------------------------
//    USER DATA STRUCTURE
// ---------------------------------------------------------------------------

struct ODriveUserData {
  // Existing telemetry
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;

  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;

  // New telemetry
  Get_Bus_Voltage_Current_msg_t last_bus_vc;
  bool received_bus_vc = false;

  Get_Error_msg_t last_error;
  bool received_error = false;
};

// User data (to store the latest ODrive telemetry)
ODriveUserData odrv_user_data;

// ---------------------------------------------------------------------------
//    HELPER FUNCTION
// ---------------------------------------------------------------------------

// Function to parse little endian uint32 from 4 bytes
uint32_t parseUint32LE(const uint8_t* data) {
  return ((uint32_t)data[0]) |
         ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) |
         ((uint32_t)data[3] << 24);
}

// ---------------------------------------------------------------------------
//    CALLBACKS
// ---------------------------------------------------------------------------

// Called automatically when a Heartbeat message arrives
void onHeartbeat(Heartbeat_msg_t &msg, void *user_data) {
  ODriveUserData* odrv_data = static_cast<ODriveUserData*>(user_data);
  odrv_data->last_heartbeat = msg;
  odrv_data->received_heartbeat = true;
}

// Called automatically when encoder feedback arrives
void onFeedback(Get_Encoder_Estimates_msg_t &msg, void *user_data) {
  ODriveUserData* odrv_data = static_cast<ODriveUserData*>(user_data);
  odrv_data->last_feedback = msg;
  odrv_data->received_feedback = true;
}

// Called automatically when Bus Voltage & Current message arrives
void onBusVC(Get_Bus_Voltage_Current_msg_t &msg, void *user_data) {
  ODriveUserData* odrv_data = static_cast<ODriveUserData*>(user_data);
  odrv_data->last_bus_vc = msg;
  odrv_data->received_bus_vc = true;
}

// Called automatically when Error message arrives
void onError(Get_Error_msg_t &msg, void *user_data) {
  ODriveUserData* odrv_data = static_cast<ODriveUserData*>(user_data);
  odrv_data->last_error = msg;
  odrv_data->received_error = true;
}

// Called for every received CAN frame; we pass it to the ODriveCAN parser
void onCanMessage(const CAN_message_t &msg) {
  // Let the ODriveCAN library handle dispatch to registered callbacks
  onReceive(msg, odrv);

  // Extract Command ID assuming it's the lower 8 bits of the CAN ID
  uint8_t command_id = msg.id & 0xFF;

  switch (command_id) {
    case 0x17: { // Get_Bus_Voltage_Current
      if (msg.len >= 8) { // Ensure enough data
        Get_Bus_Voltage_Current_msg_t bus_vc;
        memcpy(&bus_vc.Bus_Voltage, msg.buf, 4);
        memcpy(&bus_vc.Bus_Current, msg.buf + 4, 4);

        odrv_user_data.last_bus_vc = bus_vc;
        odrv_user_data.received_bus_vc = true;
      }
      break;
    }
    case 0x03: { // Get_Error
      if (msg.len >= 8) { // Ensure enough data
        Get_Error_msg_t error;
        // Parse Active_Errors (bytes 0-3) as little endian
        error.Active_Errors = parseUint32LE(msg.buf);

        // Parse Disarm_Reason (bytes 4-7) as little endian
        error.Disarm_Reason = parseUint32LE(msg.buf + 4);

        odrv_user_data.last_error = error;
        odrv_user_data.received_error = true;
      }
      break;
    }
    default:
      // Unknown Command ID; ignore or handle as needed
      break;
  }
}

// ---------------------------------------------------------------------------
//    SETUP FUNCTIONS
// ---------------------------------------------------------------------------

bool setupCan() {
  // Start CAN bus on Teensy 4.1
  can_intf.begin();
  can_intf.setBaudRate(CAN_BAUDRATE);
  can_intf.setMaxMB(16);
  can_intf.enableFIFO();
  can_intf.enableFIFOInterrupt();
  can_intf.onReceive(onCanMessage);
  return true;
}

void setup() {
  Serial.begin(115200);

  // Give the Serial monitor time to open (optional)
  while (!Serial && millis() < 3000) {
    delay(10);
  }

  Serial.println("Starting ODriveCAN Telemetry-Only Demo with Bus Current and Errors");

  // Register ODrive callbacks
  odrv.onStatus(onHeartbeat, &odrv_user_data);
  odrv.onFeedback(onFeedback, &odrv_user_data);

  // Initialize CAN
  if (!setupCan()) {
    Serial.println("CAN initialization failed. Check your wiring!");
    while (1) { /* hang */ }
  }

  Serial.println("CAN initialized. Waiting for ODrive telemetry...");
}

// ---------------------------------------------------------------------------
//    LOOP
// ---------------------------------------------------------------------------

void loop() {
  // The ODriveCAN library requires pumping events to process incoming frames
  pumpEvents(can_intf);

  // Print Heartbeat if received
  if (odrv_user_data.received_heartbeat) {
    odrv_user_data.received_heartbeat = false;  // clear the flag

    Heartbeat_msg_t &hb = odrv_user_data.last_heartbeat;
    Serial.print("[Heartbeat] Axis State: ");
    Serial.print(static_cast<int>(hb.Axis_State));  // Ensure proper type casting
    // Removed "Active Errors" as it's not present in Heartbeat_msg_t
    Serial.println();
  }

  // Print Encoder Feedback if received
  if (odrv_user_data.received_feedback) {
    odrv_user_data.received_feedback = false;  // clear the flag

    Get_Encoder_Estimates_msg_t &enc = odrv_user_data.last_feedback;
    Serial.print("[Feedback] Position: ");
    Serial.print(enc.Pos_Estimate);
    Serial.print("  Velocity: ");
    Serial.println(enc.Vel_Estimate);
  }

  // Print Bus Voltage and Current if received
  if (odrv_user_data.received_bus_vc) {
    odrv_user_data.received_bus_vc = false; // clear the flag

    Get_Bus_Voltage_Current_msg_t &bus_vc = odrv_user_data.last_bus_vc;
    Serial.print("[Bus_VC] Voltage: ");
    Serial.print(bus_vc.Bus_Voltage);
    Serial.print(" V, Current: ");
    Serial.print(bus_vc.Bus_Current);
    Serial.println(" A");
  }

  // Print Error Information if received
  if (odrv_user_data.received_error) {
    odrv_user_data.received_error = false; // clear the flag

    Get_Error_msg_t &error = odrv_user_data.last_error;
    Serial.print("[Error] Active Errors: ");
    Serial.print(error.Active_Errors, HEX);
    Serial.print(", Disarm Reason: ");
    Serial.println(error.Disarm_Reason, HEX);
  }

  // Add a small delay to avoid flooding the Serial output
  delay(10);
}