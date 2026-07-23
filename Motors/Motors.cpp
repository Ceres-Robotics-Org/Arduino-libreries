/*
  Motors.cpp - Header file for Motors library.
  
  Created by Juan Felipe Ruiz Sosa, April 16, 2025.
*/

#include "Motors.h"
#include <Arduino.h>

// Constructor
Motors::Motors()
{
  // Initialize steppers and linear motors during object construction
  create_steppers();
  _steppers_state = "check";
  _calibrating_steppers = false;
  _steppers_cal_state = "high";
  
  
  //create_linear_motors();
  
}

// Destructor
Motors::~Motors()
{
  // Clean up dynamically allocated StepperControl objects
  for (int i = 0; i < 9; i++) {
    delete _steppers[i];
  }
  /*
  // Clean up dynamically allocated LinearControl objects
  for (int i = 0; i < 4; i++) {
    delete _linear_motors[i];
  }*/

}

// Initialization method
void Motors::begin()
{

  // Initialize servo motors
  servos.begin();
  servos.setPWMFreq(60);
  
  // Initialize steppers
  for (int i = 0; i < 9; i++) {
    _steppers[i]->begin();
  }
  
  // Initialize linear motors
  /*
  for (int i = 0; i < 4; i++) {
    _linear_motors[i]->begin();
  }*/

 
}

// Method to create and initialize stepper motors
void Motors::create_steppers()
{
  float m1[3] = {25, 26, 0.036};
  float m2[3] = {27, 28, 0.036};
  float m3[3] = {40, 39, 0.036};
  float m4[3] = {38, 37, 0.036};

  float m5[3] = {29, 30, 0.0029};
  float m6[3] = {31, 32, 0.03};
  float m7[3] = {36, 35, 0.0335};
  float m8[3] = {34, 33, 0.0335};

  float m9[3] = { 5,  6, 0.1}; // Ni idea :(
 

  _steppers[0] = new StepperControl(m1[0], m1[1], m1[2]);
  _steppers[1] = new StepperControl(m2[0], m2[1], m2[2]);
  _steppers[2] = new StepperControl(m3[0], m3[1], m3[2]);
  _steppers[3] = new StepperControl(m4[0], m4[1], m4[2]);

  _steppers[4] = new StepperControl(m5[0], m5[1], m5[2]);
  _steppers[5] = new StepperControl(m6[0], m6[1], m6[2]);
  _steppers[6] = new StepperControl(m7[0], m7[1], m7[2]);
  _steppers[7] = new StepperControl(m8[0], m8[1], m8[2]);

  _steppers[8] = new StepperControl(m9[0], m9[1], m9[2]);
  
}

// Method to create and initialize linear motors
void Motors::create_linear_motors()
{
  int l1_dir1_pin = 9;
  int l1_dir2_pin = 10;
  int l2_dir1_pin = 11;
  int l2_dir2_pin = 12;
  
  _linear_motors[0] = new LinearControl(l1_dir1_pin, l1_dir2_pin);
  _linear_motors[1] = new LinearControl(l2_dir1_pin, l2_dir2_pin);
  
}

// Set positions for steppers
void Motors::set_pos_dir_steppers(const float pos_list[4])
{
  for (int i = 0; i < 4; i++) {
    _steppers[i]->set_next_pos(pos_list[i]); 
  }
}

void Motors::set_pos_Arm_stps(const float pos_list[4])
{
  for (int i = 4; i < 8; i++) {
    _steppers[i]->set_next_pos(pos_list[i]); 
  }
}

void Motors::set_pos_Sience_stps(const float pos)
{
  
  _steppers[8]->set_next_pos(pos); 
  
}

void Motors::update_cal_setts(const float data[3]){
  
  _steppers_cal_speed = data[0];
  _calibrating_motor_id = data[1];
  int state = data[2];
  if (state == 0){
    _calibrating_steppers = false;
  }
  else {
    _calibrating_steppers = true;
    if (_steppers_cal_speed == 0){
      _zero_cal_speed = true;
    }
    else {
      _zero_cal_speed = false;
      _calibration_delay = (((1250 - fabs(_steppers_cal_speed)) * 0.0008) / fabs(_steppers_cal_speed)) * 1000000;
    }
    
  }
}

// Move steppers
void Motors::update_steppers()
{
  if (!_calibrating_steppers){
    move_steppers();
  }
  else {
    if (!_zero_cal_speed){
      calibrate_steppers();
    }
    
  }
  
}

void Motors::calibrate_steppers(){
  if (_steppers_cal_state == "delay"){

    if ((micros() - _micros) >= _calibration_delay){
      
      _steppers_cal_state = "high";
    }
  }

  else if (_steppers_cal_state == "wait"){
    if ((micros() - _micros) >= 400){
      if (_steppers_prev_state == "high"){
        _steppers_cal_state = "low";
      }
      else if (_steppers_prev_state == "low"){
        _steppers_cal_state = "delay";
        _micros = micros();
      }
    }
  }

  else if (_steppers_cal_state == "high"){
    
    _steppers[_calibrating_motor_id]->high_cal(_steppers_cal_speed);

    _steppers_prev_state = "high";
    _steppers_cal_state = "wait";
    _micros = micros();
  }
  
  else if (_steppers_cal_state == "low"){
    
    _steppers[_calibrating_motor_id]->low();
    _steppers[_calibrating_motor_id]->set_current_pos();
      
    _steppers_prev_state = "low";
    _steppers_cal_state = "wait";
    _micros = micros();
  }
  
}

void Motors::move_steppers(){
  if (_steppers_state == "check"){
    for (int i = 0; i < 4; i++) {
      _steppers_bool[i] = _steppers[i]->check_pos();
      if (_steppers_bool[i]){
        _steppers_state = "high";
      }
    }
  }

  else if (_steppers_state == "wait"){
    if ((micros() - _micros) >= 600){
      if (_steppers_prev_state == "high"){
        _steppers_state = "low";
      }
      else if (_steppers_prev_state == "low"){
        _steppers_state = "check";
      }
    }
  }

  else if (_steppers_state == "high"){
    for (int i = 0; i < 4; i++) {
      if (_steppers_bool[i]){
        _steppers[i]->high();
      }
    }
    _steppers_prev_state = "high";
    _steppers_state = "wait";
    _micros = micros();
  }
  
  else if (_steppers_state == "low"){
    for (int i = 0; i < 4; i++) {
      if (_steppers_bool[i]){
        _steppers[i]->low();
      }
    }
    _steppers_prev_state = "low";
    _steppers_state = "wait";
    _micros = micros();
  }
}

// Set positions for linear motors
void Motors::set_pos_lin_motors(const float pos_list[2])
{
  for (int i = 0; i < 2; i++) {
    _linear_motors[i]->set_new_data(pos_list[i]); 
  }
  Serial.println("Cachumbin: Pipipi");
}

// Move linear motors
void Motors::move_lin_motors()
{
  for (int i = 0; i < 2; i++) {
    _linear_motors[i]->move();
  }
}

void Motors::moveServo(uint8_t canal, uint8_t angulo) {
  angulo = constrain(angulo, 0, 180);
  uint16_t pulso = map(angulo, 0, 180, _minPulse, _maxPulse);
  servos.setPWM(canal, 0, pulso);
}

// GETTERS

float* Motors::getSteppersPos(){
  static float pos[4];
  for (int i = 0; i < 4; i++){
    pos[i] = _steppers[i]->_current_pos;
  }
  return pos;
}