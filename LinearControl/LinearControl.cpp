/*
  LinearControl.cpp - Library for controlling linear motors.
  
  Created by Juan Felipe Ruiz, October 26, 2024.
*/

#include "Arduino.h"
#include "LinearControl.h"

// Constructor
LinearControl::LinearControl(int dir1_pin, int dir2_pin) {
  _dir1_pin = dir1_pin;
  _dir2_pin = dir2_pin;
  _current_pos = 50.0;
  _target_pos = 50.0;
  _calibrated = false;
 
}

// Initialization
void LinearControl::begin() {
  pinMode(_dir1_pin, OUTPUT);
  pinMode(_dir2_pin, OUTPUT);
  
  // Initialize pins to LOW (motor stopped)
  digitalWrite(_dir1_pin, LOW);
  digitalWrite(_dir2_pin, LOW);
  _calibrate_time = millis();
}

void LinearControl::set_new_pos(float pos){

  _target_pos = pos;
  float diff = _target_pos - _current_pos;

  if (diff != 0){
    _moving = true;
    _millis = millis();
    _move_time = (fabs(diff) / 9) * 1000;
    
    if (diff > 0){
      _dir = 1;
      digitalWrite(_dir1_pin, LOW);
      digitalWrite(_dir2_pin, HIGH);
    }
    else if (diff < 0){
      _dir = -1;
      digitalWrite(_dir2_pin, LOW);
      digitalWrite(_dir1_pin, HIGH);
    }
  }
}

void LinearControl::set_new_data(float data){
   Serial.println(data);
  _move_state = (int)data;
   Serial.println("Cachumbin:");
}

void LinearControl::move(){
  if (!_calibrated){
    float actual_time = millis();
    float delta = actual_time - _calibrate_time;
    if (delta < 20000){
      digitalWrite(_dir1_pin, HIGH);
      digitalWrite(_dir2_pin, LOW);
    }
    else {
      digitalWrite(_dir2_pin, LOW);
      digitalWrite(_dir1_pin, LOW);
      _calibrated = true;
    }
  }
  else if (_moving){
    /*
    update_current_pos();
    if (_current_pos != _target_pos){
      float actual_time = millis();
      float delta = actual_time - _millis;
      
      if (delta >= _move_time){
        digitalWrite(_dir1_pin, LOW);
        digitalWrite(_dir2_pin, LOW);
        _moving = false;
        _current_pos = _target_pos;
      }
    }*/
   if (_move_state == 0){
    digitalWrite(_dir2_pin, LOW);
    digitalWrite(_dir1_pin, LOW);
   }
   else if (_move_state == 1){
    digitalWrite(_dir1_pin, LOW);
    digitalWrite(_dir2_pin, HIGH);
   }
   else if (_move_state == -1){
    digitalWrite(_dir2_pin, LOW);
    digitalWrite(_dir1_pin, HIGH);
   }
  }
}

void LinearControl::update_current_pos(){
  float actual_time = millis();
  float delta = actual_time - _millis;

  if (_dir == 1){
    _current_pos += (delta * 9000);
  }
  else {
    _current_pos -= (delta * 9000);
  }

  if (_current_pos > 50){
    _current_pos = 50.0;
  }
  else if (_current_pos < 0){
    _current_pos = 0;
  }
}
