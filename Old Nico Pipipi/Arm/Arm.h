/*
  Rover.h - Header file for Rover library.
  
  Created by Juan Felipe Ruiz, October 26, 2024.
  Modificado para integrar ODrives, Diciembre 2024.
*/

#ifndef ARM_H
#define ARM_H

#include "Arduino.h"
#include <StepperControl.h>      
#include <Adafruit_PWMServoDriver.h>

// Incluir las librerías ODrive
#include "ODriveCAN.h"
#include "ODriveEnums.h" 
#include <FlexCAN_T4.h>

// Definiciones para ODrive
#define ODRV0_NODE_ID 0
#define ODRV1_NODE_ID 1

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
  float last_current = 0.0;
};

struct ServoCalibration {
  uint16_t minMicros = 500;   // Valor por defecto para 0°
  uint16_t maxMicros = 2500;  // Valor por defecto para 180°
  float minAngle = 0.0;
  float maxAngle = 180.0;
};

class Arm {
  public:
    Arm();                       // Constructor
    ~Arm();                      // Destructor
    
    void begin();                  // Initialization method
    
    // Steppers
    void set_pos_dir_steppers(const float pos_list[4]);
    void update_cal_setts(const float data[3]);
    void move_steppers();
    void update_steppers();
    void calibrate_steppers();

    // ODrives
    void set_pos_odrives(const float pos_list[2]); 
    void update_odrives(); 
    void calibrate_odrive(int id, float pos);
    // Funciones para obtener feedback de ODrives
    bool get_odrive_feedback(int odrive_id, float &position, float &velocity);
    bool get_odrive_current(int odrive_id, float &current);
    //void calibrate_odrive(int id, float pos);

    ODriveCAN* _odrives[2];

    // Servos

    void setServo(uint8_t servoId, uint16_t position);
    void setServoAngle(uint8_t servoId, float angle);
    void setServoCalibration(uint8_t servoId, uint16_t minMicros, uint16_t maxMicros, float minAngle, float maxAngle);

  private:
    void create_steppers();
    void init_odrives();
    void request_odrive_currents();

    // Servos
    Adafruit_PWMServoDriver _pwm;
    ServoCalibration _servoCal[16]; 

    // Steppers
    StepperControl* _steppers[4];
    String _steppers_state;
    String _steppers_cal_state;
    String _steppers_prev_state;
    float _steppers_cal_speed;
    bool _steppers_bool[4];
    bool _calibrating_steppers;
    float _calibration_delay;
    bool _zero_cal_speed;
    int _calibrating_motor_id;
    unsigned long _micros;

    // ODrives y datos
    
    ODriveUserData _odrive_data[2];


    // CAN2 para ODrives
    FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> _Can1;
    elapsedMillis _current_request_timer;
};

#endif
