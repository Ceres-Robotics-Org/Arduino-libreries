/*
  StepperControl.cpp - Library for controlling a stepper motor.

  Created by Juan Felipe Ruiz, October 15, 2024.
*/

#include "Arduino.h"
#include "StepperControl.h"
#include <math.h>

// Constructor
StepperControl::StepperControl(int pulse_pin, int dir_pin, float angle_pulse)
{
  _pulse_pin = pulse_pin;
  _dir_pin = dir_pin;
  _angle_pulse = angle_pulse;
  _current_pos = 0.0;
  _next_pos = 0.0;
  _mode_dir = 0;
  _dir_pin_state = true;
}

// Initialize pins
void StepperControl::begin()
{
  pinMode(_pulse_pin, OUTPUT);
  pinMode(_dir_pin, OUTPUT);
  digitalWrite(_pulse_pin, LOW);
  digitalWrite(_dir_pin, LOW);
  _stepper_state = "check";
}

// Set direction (unused in current implementation)
void StepperControl::set_dir(int dir)
{
  _mode_dir = dir; 
}

// Set next position
void StepperControl::set_next_pos(float angle)
{
  _next_pos = angle; 
}

void StepperControl::set_current_pos(){
  _current_pos = 0;
}

// Move stepper


bool StepperControl::check_pos()
{
  float difference = _next_pos - _current_pos;
  return fabs(difference) >= _angle_pulse;
}

void StepperControl::high()
{
  
  float difference = _next_pos - _current_pos;
  if (difference < 0){
    _current_pos -= _angle_pulse;
    digitalWrite(_dir_pin, HIGH);
  }
  else {
    _current_pos += _angle_pulse;
    digitalWrite(_dir_pin, LOW);
  }
  digitalWrite(_pulse_pin, HIGH);
}

void StepperControl::low()
{
  digitalWrite(_pulse_pin, LOW);
}

void StepperControl::high_cal(float speed){
  digitalWrite(_pulse_pin, HIGH);

  if (speed < 0){
    digitalWrite(_dir_pin, LOW);
  }
  else {
    digitalWrite(_dir_pin, HIGH);
  }
}

void StepperControl::set_pulse_delay(int p_delay){
  _pulse_delay = p_delay;
}

void StepperControl::move_stepper(){
  if (_stepper_state == "check"){
    
    _stepper_bool = check_pos();
    if (_stepper_bool){
      _stepper_state = "high";
    }
    
  }

  else if (_stepper_state == "wait"){
    if ((micros() - _micros) >= _pulse_delay){
      if (_stepper_prev_state == "high"){
        _stepper_state = "low";
      }
      else if (_stepper_prev_state == "low"){
        _stepper_state = "check";
      }
    }
  }

  else if (_stepper_state == "high"){
    
    if (_stepper_bool){
      high();
    }
    
    _stepper_prev_state = "high";
    _stepper_state = "wait";
    _micros = micros();
  }
  
  else if (_stepper_state == "low"){
    
    if (_stepper_bool){
      low();
    }
  
    _stepper_prev_state = "low";
    _stepper_state = "wait";
    _micros = micros();
  }

}

// Get current position
float StepperControl::get_pos()
{
  return _current_pos;
}
