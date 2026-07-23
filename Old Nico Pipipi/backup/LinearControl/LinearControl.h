/*
  LinearControl.h - Library for controlling linear motors.
  
  Created by Juan Felipe Ruiz, October 26, 2024.
*/

#ifndef LINEARCONTROL_H
#define LINEARCONTROL_H

#include "Arduino.h"

class LinearControl {
  public:
    // Constructor
    LinearControl(int dir1_pin, int dir2_pin);
    
    // Initialization
    void begin();
    
    void calibrate();
    // Set target position (in mm)
    void set_new_pos(float pos);

    void set_new_data(float data);

    void move();

    void update_current_pos();
    
  private:
    // Control pins
    int _dir1_pin;
    int _dir2_pin;
    
    // Motor position
    float _current_pos;    // Current position in mm
    float _target_pos;     // Target position in mm
    float _millis;
    float _move_time;
    int   _dir;
    bool  _moving;
    float _calibrate_time;
    bool  _calibrated;
    int   _move_state;
    
    // Movement parameters
    const float max_pos = 50.0;
    const float min_pos = 0.0;
    const float speed = 10.0;  // 10mm/s
    
};

#endif
