#include <Arduino.h>
#include <FlexCAN_T4.h>
#undef CAN_ERROR_BUS_OFF

#include "OdrivesManager.h"

// Data
MotorData motorsInfo[6]; 

// per‑drive storage for callbacks
struct DriveData {
  Heartbeat_msg_t             hb;
  bool                        got_hb = false;
  Get_Encoder_Estimates_msg_t fb;
  bool                        got_fb = false;
} _driveData[6];

float roundToDecimals(float value, int decimals) {
  float factor = pow(10, decimals);  // Calcular la potencia de 10
  return round(value * factor) / factor;  // Redondear y dividir por el factor
}

// Teensy CAN interface
static FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> _can;

// wrap & instantiate drives
static ODriveCAN _drives[NUM_DRIVES] = {
  { wrap_can_intf(_can), NODE_IDS[0] },
  { wrap_can_intf(_can), NODE_IDS[1] },
  { wrap_can_intf(_can), NODE_IDS[2] },
  { wrap_can_intf(_can), 3},
  { wrap_can_intf(_can), 4},
  { wrap_can_intf(_can), 5}
};

// ——— callbacks ———

static inline void onCanMessage(const CAN_message_t &msg) {
  for (auto &drv : _drives) onReceive(msg, drv);
}

static inline void onHeartbeat(Heartbeat_msg_t &msg, void *ud) {
  auto d = static_cast<DriveData*>(ud);
  d->hb      = msg;
  d->got_hb  = true;
}

static inline void onFeedback(Get_Encoder_Estimates_msg_t &msg, void *ud) {
  auto d = static_cast<DriveData*>(ud);
  d->fb      = msg;
  d->got_fb  = true;
}

// ——— public API ———

bool initOdriveCAN() {
  _can.begin();
  _can.setBaudRate(CAN_BAUD);
  _can.setMaxMB(16);
  _can.enableFIFO();
  _can.enableFIFOInterrupt();
  _can.onReceive(onCanMessage);

  for (int i = 0; i < NUM_MDRIVES; i++) {
    _drives[i].onStatus  (onHeartbeat, &_driveData[i]);
    _drives[i].onFeedback(onFeedback, &_driveData[i]);
  }
  
  for (int i = 4; i < NUM_ADRIVES + 4; i++) {
    _drives[i].onStatus  (onHeartbeat, &_driveData[i]);
    _drives[i].onFeedback(onFeedback, &_driveData[i]);
  } 
  return true;
}

void waitForHeartbeats() {
  Serial.println("Waiting for ODrive heartbeats...");
  while (!(_driveData[0].got_hb
        && _driveData[1].got_hb
        && _driveData[2].got_hb)) {
    pumpCan();
    delay(20);
  }
  Serial.println("…all drives respond");
}

void enableClosedLoop() {
  Serial.println("Enabling closed-loop control...");
  for (int i = 0; i < NUM_MDRIVES; i++) {
    while (_driveData[i].hb.Axis_State
           != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
      _drives[i].clearErrors();
      _drives[i].setState(AXIS_STATE_CLOSED_LOOP_CONTROL);
      // give it a bit of time to switch
      for (int k = 0; k < 10; k++) {
        pumpCan();
        delay(5);
      }
    }
    
  }
  
  for (int i = 4; i < NUM_ADRIVES + 4; i++) {
    while (_driveData[i].hb.Axis_State
           != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
      _drives[i].clearErrors();
      _drives[i].setState(AXIS_STATE_CLOSED_LOOP_CONTROL);
      // give it a bit of time to switch
      for (int k = 0; k < 10; k++) {
        pumpCan();
        delay(5);
      }
    }
  }

  Serial.println("…closed-loop ON");
  pumpCan();
  delay(500);

  Serial.println("Mode Config");
  for (int i = 0; i < NUM_MDRIVES; i++) {
    _drives[i].setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  }
  for (int i = 4; i < NUM_ADRIVES + 4; i++) {
    _drives[i].setControllerMode(ODriveControlMode::CONTROL_MODE_POSITION_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  }
  Serial.println("Mode Config :)");
}

void pumpCan() {
  pumpEvents(_can);
}

void printBusVoltageCurrent() {
  static unsigned long last = 0;
  if (millis() - last < 5000) return;
  last = millis();

  Get_Bus_Voltage_Current_msg_t v;
  for (int i = 0; i < NUM_MDRIVES; i++) {
    if (_drives[i].request(v, 20)) {
      motorsInfo[i].vol = roundToDecimals(v.Bus_Voltage, 1);
      motorsInfo[i].curr = roundToDecimals(v.Bus_Current, 1);
      
    }/* else {
      Serial.print("drv"); Serial.print(i);
      Serial.println(" V/I req fail");
    }*/
  }
}

void  getOdriveData() {
  for (int i = 0; i < NUM_MDRIVES + NUM_ADRIVES; i++) {
    if (_driveData[i].got_fb) {
      motorsInfo[i].pos = roundToDecimals(_driveData[i].fb.Pos_Estimate, 1);
      motorsInfo[i].vel = roundToDecimals(_driveData[i].fb.Vel_Estimate, 1);
      _driveData[i].got_fb = false;
    }
  }
  printBusVoltageCurrent();
}

void moveMDrives(float velocity[4]) {
  for (int i = 0; i < NUM_MDRIVES; i++) {
    _drives[i].setVelocity(velocity[i]);
  }
}

void moveADrives(float position[2]) {
  for (int i = 4; i < NUM_ADRIVES + 4; i++) {
    _drives[i].setPosition(position[i-4]);
  }
}
