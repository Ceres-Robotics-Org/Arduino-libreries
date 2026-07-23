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
  digitalWrite(_pulse_pin, HIGH);
  float difference = _next_pos - _current_pos;
  if (difference < 0){
    _current_pos -= _angle_pulse;
    digitalWrite(_dir_pin, HIGH);
  }
  else {
    _current_pos += _angle_pulse;
    digitalWrite(_dir_pin, LOW);
  }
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

// Get current position
float StepperControl::get_pos()
{
  return _current_pos;
}
