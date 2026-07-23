/*
  Motors.h - Header file for Motors library.
  
  Created by Juan Felipe Ruiz Sosa, April 16, 2025.
*/

#ifndef MOTORS_H
#define MOTORS_H

#include "Arduino.h"
#include <StepperControl.h>      
#include <LinearControl.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>


class Motors {
  public:

    // Main Functions 
    Motors();                       // Constructor
    ~Motors();                      // Destructor
    
    void begin();                  // Initialization method
    
    // Steppers
    void set_pos_dir_steppers(const float pos_list[4]);
    void set_pos_Arm_stps(const float pos_list[4]);
    void set_pos_Sience_stps(const float pos);
    
    void update_cal_setts(const float data[3]);
    void move_steppers();
    void update_steppers();
    void calibrate_steppers();

    // Linear Motors
    void set_pos_lin_motors(const float pos_list[2]);
    void move_lin_motors();

    // Servo Motors
    void moveServo(uint8_t canal, uint8_t angulo);

    // Getters
    float* getSteppersPos();

  private:
    void create_steppers();
    void create_linear_motors();

    // Steppers
    StepperControl* _steppers[9];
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
    LinearControl* _linear_motors[2];

    // Servo Motors
    Adafruit_PWMServoDriver servos = Adafruit_PWMServoDriver(0x40);
    uint16_t _minPulse = 172, _maxPulse = 565;

};

#endif