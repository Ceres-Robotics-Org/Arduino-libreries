/*
  Rover.h - Header file for Rover library.
  
  Created by Juan Felipe Ruiz, October 26, 2024.
  Modificado para integrar ODrives, Diciembre 2024.
*/

#ifndef ROVER_H
#define ROVER_H

#include "Arduino.h"
#include <StepperControl.h>      
#include <LinearControl.h>

// Incluir las librerías ODrive
#include "ODriveCAN.h"
#include "ODriveEnums.h" 
#include <FlexCAN_T4.h>

// Definiciones para ODrive
#define ODRV0_NODE_ID 0
#define ODRV1_NODE_ID 1
#define ODRV2_NODE_ID 2
#define ODRV3_NODE_ID 3

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
  float last_current = 0.0;
};


class Rover {
  public:
    Rover();                       // Constructor
    ~Rover();                      // Destructor
    
    void begin();                  // Initialization method
    
    // Steppers
    void set_pos_dir_steppers(const float pos_list[4]);
    void update_cal_setts(const float data[3]);
    void move_steppers();
    void update_steppers();
    void calibrate_steppers();

    // Linear Motors
    void set_pos_lin_motors(const float pos_list[2]);
    void move_lin_motors();

    // ODrives
    void set_vel_odrives(const float vel_list[4]); 
    void update_odrives(); 
    // Funciones para obtener feedback de ODrives
    bool get_odrive_feedback(int odrive_id, float &position, float &velocity);
    bool get_odrive_current(int odrive_id, float &current);

    ODriveCAN* _odrives[4];

  private:
    void create_steppers();
    void create_linear_motors();
    void init_odrives();
    void request_odrive_currents();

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

    // Linear Motors
    LinearControl* _linear_motors[4];

    // ODrives y datos
    
    ODriveUserData _odrive_data[4];

    // CAN2 para ODrives
    FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> _Can1;
    elapsedMillis _current_request_timer;
};

#endif