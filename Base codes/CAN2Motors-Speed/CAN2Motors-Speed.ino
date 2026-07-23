#include <Arduino.h>
#include "ODriveCAN.h"
#include "ODriveEnums.h" // Include this to access control mode enums

/* Configuration of example sketch -------------------------------------------*/

// CAN bus baudrate. Make sure this matches for every device on the bus
#define CAN_BAUDRATE 250000

// ODrive node IDs
#define ODRV0_NODE_ID 0
#define ODRV1_NODE_ID 1
#define ODRV2_NODE_ID 2
#define ODRV3_NODE_ID 3

// Uncomment below the line that corresponds to your hardware.
#define IS_TEENSY_BUILTIN // Teensy boards with built-in CAN interface (e.g. Teensy 4.1)

/* Board-specific includes ---------------------------------------------------*/

#ifdef IS_TEENSY_BUILTIN
// See https://github.com/tonton81/FlexCAN_T4
// clone https://github.com/tonton81/FlexCAN_T4.git into /src
#include <FlexCAN_T4.h>
#include "ODriveFlexCAN.hpp"
struct ODriveStatus; // hack to prevent teensy compile error
#endif // IS_TEENSY_BUILTIN

/* Board-specific settings ---------------------------------------------------*/

/* Teensy */

#ifdef IS_TEENSY_BUILTIN

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can_intf;

bool setupCan() {
  can_intf.begin();
  can_intf.setBaudRate(CAN_BAUDRATE);
  can_intf.setMaxMB(16);
  can_intf.enableFIFO();
  can_intf.enableFIFOInterrupt();
  can_intf.onReceive(onCanMessage);
  return true;
}

#endif // IS_TEENSY_BUILTIN

/* Example sketch ------------------------------------------------------------*/

// Instantiate ODrive objects
ODriveCAN odrv0(wrap_can_intf(can_intf), ODRV0_NODE_ID); // ODrive with node ID 0
ODriveCAN odrv1(wrap_can_intf(can_intf), ODRV1_NODE_ID); // ODrive with node ID 1
ODriveCAN odrv2(wrap_can_intf(can_intf), ODRV2_NODE_ID); // ODrive with node ID 2
ODriveCAN odrv3(wrap_can_intf(can_intf), ODRV3_NODE_ID); // ODrive with node ID 3

ODriveCAN* odrives[] = {&odrv0, &odrv1, &odrv2, &odrv3}; // Array of ODriveCAN instances

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
};

// User data for each ODrive
ODriveUserData odrv0_user_data;
ODriveUserData odrv1_user_data;
ODriveUserData odrv2_user_data;
ODriveUserData odrv3_user_data;

// Callback when a Heartbeat message arrives
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

// Callback when a feedback message arrives
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Callback for every CAN message
void onCanMessage(const CanMsg& msg) {
  for (auto odrive : odrives) {
    onReceive(msg, *odrive);
  }
}

void setup() {
  Serial.begin(115200);

  // Wait for the serial port to open
  for (int i = 0; i < 30 && !Serial; ++i) {
    delay(100);
  }
  delay(200);

  Serial.println("Starting ODriveCAN demo");

  // Register callbacks for all ODrives
  odrv0.onFeedback(onFeedback, &odrv0_user_data);
  odrv0.onStatus(onHeartbeat, &odrv0_user_data);

  odrv1.onFeedback(onFeedback, &odrv1_user_data);
  odrv1.onStatus(onHeartbeat, &odrv1_user_data);

  odrv2.onFeedback(onFeedback, &odrv2_user_data);
  odrv2.onStatus(onHeartbeat, &odrv2_user_data);

  odrv3.onFeedback(onFeedback, &odrv3_user_data);
  odrv3.onStatus(onHeartbeat, &odrv3_user_data);

  // Initialize the CAN bus
  if (!setupCan()) {
    Serial.println("CAN failed to initialize: reset required");
    while (true); // spin indefinitely
  }

  Serial.println("Waiting for ODrives...");
  // Wait for all ODrives to send a heartbeat
  while (!odrv0_user_data.received_heartbeat ||
         !odrv1_user_data.received_heartbeat ||
         !odrv2_user_data.received_heartbeat ||
         !odrv3_user_data.received_heartbeat) {
    pumpEvents(can_intf);
    delay(100);
  }

  Serial.println("Found all ODrives");

  // Request bus voltage and current from all ODrives
  Serial.println("Attempting to read bus voltage and current");
  Get_Bus_Voltage_Current_msg_t vbus0, vbus1, vbus2, vbus3;
  if (!odrv0.request(vbus0, 1)) {
    Serial.println("ODrive 0 vbus request failed!");
    while (true); // spin indefinitely
  }
  if (!odrv1.request(vbus1, 1)) {
    Serial.println("ODrive 1 vbus request failed!");
    while (true); // spin indefinitely
  }
  if (!odrv2.request(vbus2, 1)) {
    Serial.println("ODrive 2 vbus request failed!");
    while (true); // spin indefinitely
  }
  if (!odrv3.request(vbus3, 1)) {
    Serial.println("ODrive 3 vbus request failed!");
    while (true); // spin indefinitely
  }

  Serial.print("ODrive 0 DC voltage [V]: ");
  Serial.println(vbus0.Bus_Voltage);
  Serial.print("ODrive 0 DC current [A]: ");
  Serial.println(vbus0.Bus_Current);

  Serial.print("ODrive 1 DC voltage [V]: ");
  Serial.println(vbus1.Bus_Voltage);
  Serial.print("ODrive 1 DC current [A]: ");
  Serial.println(vbus1.Bus_Current);

  Serial.print("ODrive 2 DC voltage [V]: ");
  Serial.println(vbus2.Bus_Voltage);
  Serial.print("ODrive 2 DC current [A]: ");
  Serial.println(vbus2.Bus_Current);

  Serial.print("ODrive 3 DC voltage [V]: ");
  Serial.println(vbus3.Bus_Voltage);
  Serial.print("ODrive 3 DC current [A]: ");
  Serial.println(vbus3.Bus_Current);

  // Enable closed-loop control for all ODrives
  Serial.println("Enabling closed-loop control...");
  while (odrv0_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL ||
         odrv1_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL ||
         odrv2_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL ||
         odrv3_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
    odrv0.clearErrors();
    odrv1.clearErrors();
    odrv2.clearErrors();
    odrv3.clearErrors();
    delay(1);
    odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    odrv1.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    odrv2.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    odrv3.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);

    // Pump events for 150ms
    for (int i = 0; i < 15; ++i) {
      delay(10);
      pumpEvents(can_intf);
    }
  }

  Serial.println("All ODrives running!");

  // Set control mode to velocity control for all ODrives
  Serial.println("Setting control mode to velocity control...");
  odrv0.setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  odrv1.setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  odrv2.setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  odrv3.setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
}

float velocities[4] = {0.0f, 0.0f, 0.0f, 0.0f};

unsigned long lastCurrentPrintTime = 0;
const unsigned long currentPrintInterval = 2000; // Print current every 2 seconds

void loop() {
  pumpEvents(can_intf); // Handle incoming CAN messages

  // Read serial input
  while (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) {
      continue;
    }
    // Parse the input
    int spaceIndex = input.indexOf(' ');
    if (spaceIndex == -1) {
      Serial.println("Invalid input. Please enter: <id> <velocity>");
      continue;
    }
    String idStr = input.substring(0, spaceIndex);
    String velStr = input.substring(spaceIndex + 1);

    int id = idStr.toInt();
    float velocity = velStr.toFloat();

    if (id < 0 || id > 3) {
      Serial.println("Invalid ODrive ID. Must be between 0 and 3.");
      continue;
    }

    velocities[id] = velocity;

    Serial.print("Set velocity of ODrive ");
    Serial.print(id);
    Serial.print(" to ");
    Serial.println(velocity);
  }

  // Send velocities to ODrives
  odrv0.setVelocity(velocities[0]);
  odrv1.setVelocity(velocities[1]);
  odrv2.setVelocity(velocities[2]);
  odrv3.setVelocity(velocities[3]);

  // Print position and velocity for Serial Plotter
  if (odrv0_user_data.received_feedback) {
    Get_Encoder_Estimates_msg_t feedback = odrv0_user_data.last_feedback;
    odrv0_user_data.received_feedback = false;
    Serial.print("odrv0-pos:");
    Serial.print(feedback.Pos_Estimate);
    Serial.print(",");
    Serial.print("odrv0-vel:");
    Serial.print(feedback.Vel_Estimate);
    Serial.print(",");
  }

  if (odrv1_user_data.received_feedback) {
    Get_Encoder_Estimates_msg_t feedback = odrv1_user_data.last_feedback;
    odrv1_user_data.received_feedback = false;
    Serial.print("odrv1-pos:");
    Serial.print(feedback.Pos_Estimate);
    Serial.print(",");
    Serial.print("odrv1-vel:");
    Serial.print(feedback.Vel_Estimate);
    Serial.print(",");
  }

  if (odrv2_user_data.received_feedback) {
    Get_Encoder_Estimates_msg_t feedback = odrv2_user_data.last_feedback;
    odrv2_user_data.received_feedback = false;
    Serial.print("odrv2-pos:");
    Serial.print(feedback.Pos_Estimate);
    Serial.print(",");
    Serial.print("odrv2-vel:");
    Serial.print(feedback.Vel_Estimate);
    Serial.print(",");
  }

  if (odrv3_user_data.received_feedback) {
    Get_Encoder_Estimates_msg_t feedback = odrv3_user_data.last_feedback;
    odrv3_user_data.received_feedback = false;
    Serial.print("odrv3-pos:");
    Serial.print(feedback.Pos_Estimate);
    Serial.print(",");
    Serial.print("odrv3-vel:");
    Serial.println(feedback.Vel_Estimate);
  }

  // Add this block to print current every few moments
  if (millis() - lastCurrentPrintTime >= currentPrintInterval) {
    lastCurrentPrintTime = millis();

    // Request bus voltage and current from all ODrives
    Get_Bus_Voltage_Current_msg_t vbus[4];
    bool success = true;

    if (!odrv0.request(vbus[0], 1)) {
      Serial.println("ODrive 0 vbus request failed!");
      success = false;
    }
    if (!odrv1.request(vbus[1], 1)) {
      Serial.println("ODrive 1 vbus request failed!");
      success = false;
    }
    if (!odrv2.request(vbus[2], 1)) {
      Serial.println("ODrive 2 vbus request failed!");
      success = false;
    }
    if (!odrv3.request(vbus[3], 1)) {
      Serial.println("ODrive 3 vbus request failed!");
      success = false;
    }

    if (success) {
      // Print the currents
      Serial.print("ODrive 0 DC current [A]: ");
      Serial.println(vbus[0].Bus_Current);
      Serial.print("ODrive 1 DC current [A]: ");
      Serial.println(vbus[1].Bus_Current);
      Serial.print("ODrive 2 DC current [A]: ");
      Serial.println(vbus[2].Bus_Current);
      Serial.print("ODrive 3 DC current [A]: ");
      Serial.println(vbus[3].Bus_Current);
    }
  }
}
