/*
  Rover.cpp - Library for controlling a Rover.
  
  Created by Juan Felipe Ruiz, October 26, 2024.
  Modificado para integrar ODrives, Diciembre 2024.
*/

#include "Rover.h"
#include <Arduino.h>
#include <ODriveFlexCAN.hpp> // para wrap_can_intf
#include "ODriveEnums.h"

// Variables y callbacks globales para ODrives

// Se requiere una función global para el callback de mensajes CAN2.
static Rover* global_rover_instance = nullptr;

// Después de todos los includes
void onCanMessageODrives(const CanMsg& msg) {
  // Implementación que redirige a global_rover_instance
  if (global_rover_instance) {
    for (int i = 0; i < 4; i++) {
      onReceive(msg, *global_rover_instance->_odrives[i]);
    }
  }
}

// Callbacks para Heartbeat y Feedback

static void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

static void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Constructor
Rover::Rover()
{
  // Initialize steppers and linear motors during object construction
  create_steppers();
  _steppers_state = "check";
  _calibrating_steppers = false;
  _steppers_cal_state = "high";
  
  
  create_linear_motors();
  
  // Guardar instancia global para callbacks
  global_rover_instance = this;

  // Inicializar punteros odrives
  
  for (int i = 0; i < 4; i++) {
    _odrives[i] = nullptr;
  }
}

// Destructor
Rover::~Rover()
{
  // Clean up dynamically allocated StepperControl objects
  for (int i = 0; i < 9; i++) {
    delete _steppers[i];
  }
  
  // Clean up dynamically allocated LinearControl objects
  for (int i = 0; i < 4; i++) {
    delete _linear_motors[i];
  }

  // ODrives se destruyen automáticamente al salir si fueran dinámicos
  // Aquí ODriveCAN no se crea dinámicamente. Podríamos crearlos dinámicamente.
  
  for (int i = 0; i < 4; i++) {
    if (_odrives[i]) {
      delete _odrives[i];
      _odrives[i] = nullptr;
    }
  }
}

// Initialization method
void Rover::begin()
{
  // Initialize steppers
  for (int i = 0; i < 9; i++) {
    _steppers[i]->begin();
  }
  
  // Initialize linear motors
  for (int i = 0; i < 4; i++) {
    _linear_motors[i]->begin();
  }

  // Inicializar ODrives
  init_odrives();
}

// Method to create and initialize stepper motors
void Rover::create_steppers()
{
  // { Pulse, Dir, Angle_Pulse}
  float m1[3] = {25, 26, 0.036}
  float m2[3] = {27, 28, 0.036}
  float m3[3] = {40, 39, 0.036}
  float m4[3] = {38, 37, 0.036}

  float m5[3] = {29, 30, 0.0029}
  float m6[3] = {31, 32, 0.03}
  float m7[3] = {36, 35, 0.0335}
  float m8[3] = {34, 33, 0.0335}

  float m9[3] = {4, 5, 0.036}
 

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
void Rover::create_linear_motors()
{
  int l1_dir1_pin = 6;
  int l1_dir2_pin = 7;
  int l2_dir1_pin = 8;
  int l2_dir2_pin = 9;
  int l3_dir1_pin = 41;
  int l3_dir2_pin = 40;
  int l4_dir1_pin = 39;
  int l4_dir2_pin = 38;
  
  _linear_motors[0] = new LinearControl(l1_dir1_pin, l1_dir2_pin);
  _linear_motors[1] = new LinearControl(l2_dir1_pin, l2_dir2_pin);
  _linear_motors[2] = new LinearControl(l3_dir1_pin, l3_dir2_pin);
  _linear_motors[3] = new LinearControl(l4_dir1_pin, l4_dir2_pin);
  
}

void Rover::init_odrives() {
  // Inicializar CAN2
  _Can1.begin();
  _Can1.setBaudRate(250000);
  _Can1.setMaxMB(16);
  _Can1.enableFIFO();
  _Can1.enableFIFOInterrupt();
  _Can1.onReceive(onCanMessageODrives);

  // Crear las instancias ODrive
  _odrives[0] = new ODriveCAN(wrap_can_intf(_Can1), ODRV0_NODE_ID);
  _odrives[1] = new ODriveCAN(wrap_can_intf(_Can1), ODRV1_NODE_ID);
  _odrives[2] = new ODriveCAN(wrap_can_intf(_Can1), ODRV2_NODE_ID);
  _odrives[3] = new ODriveCAN(wrap_can_intf(_Can1), ODRV3_NODE_ID);

  // Registrar callbacks
  for (int i = 0; i < 4; i++) {
    _odrives[i]->onFeedback(onFeedback, &_odrive_data[i]);
    _odrives[i]->onStatus(onHeartbeat, &_odrive_data[i]);
  }

  // Esperar heartbeats de todos
  unsigned long start = millis();
  while ( (millis() - start) < 5000 ) {
    pumpEvents(_Can1);
    bool all_received = true;
    for (int i = 0; i < 4; i++) {
      if (!_odrive_data[i].received_heartbeat) {
        all_received = false;
        break;
      }
    }
    if (all_received) break;
    delay(100);
  }

  // Intentar poner todos en CLC (CLOSED_LOOP_CONTROL)
  for (int i = 0; i < 4; i++) {
    _odrives[i]->clearErrors();
    _odrives[i]->setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
  }

  delay(500);
  pumpEvents(_Can1);

  // Establecer modo de control Velocidad
  for (int i = 0; i < 4; i++) {
    _odrives[i]->setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  }

  // Inicialmente sin velocidad
  float vel_init[4] = {0,0,0,0};
  set_vel_odrives(vel_init);
}

// Set positions for steppers
void Rover::set_pos_dir_steppers(const float pos_list[4])
{
  for (int i = 0; i < 4; i++) {
    _steppers[i]->set_next_pos(pos_list[i]); 
  }
}

void Rover::update_cal_setts(const float data[3]){
  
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
void Rover::update_steppers()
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

void Rover::calibrate_steppers(){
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

void Rover::move_steppers(){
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
void Rover::set_pos_lin_motors(const float pos_list[2])
{
  for (int i = 0; i < 4; i++) {
    _linear_motors[i]->set_new_data(pos_list[0]); 
  }
}

// Move linear motors
void Rover::move_lin_motors()
{
  for (int i = 0; i < 4; i++) {
    _linear_motors[i]->move();
  }
}

// Set velocities for ODrives
void Rover::set_vel_odrives(const float vel_list[4]) {
  for (int i = 0; i < 4; i++) {
    if (_odrives[i]) {
      _odrives[i]->setVelocity(vel_list[i]);
    }
  }
}

// Update ODrives: llamar a pumpEvents para procesar feedback
void Rover::update_odrives() {
  //pumpEvents(_Can1);

  
}

// Obtener feedback de posición y velocidad de un ODrive
bool Rover::get_odrive_feedback(int odrive_id, float &position, float &velocity) {
  if (odrive_id < 0 || odrive_id > 3) return false;
  if (_odrive_data[odrive_id].received_feedback) {
    position = _odrive_data[odrive_id].last_feedback.Pos_Estimate;
    velocity = _odrive_data[odrive_id].last_feedback.Vel_Estimate;
    return true;
  }
  return false;
}

// Solicitar corriente a todos los ODrives y actualizar valores
void Rover::request_odrive_currents() {
  for (int i = 0; i < 4; i++) {
    Get_Bus_Voltage_Current_msg_t vbus;
    if (_odrives[i]->request(vbus, 1)) {
      // Tomar Bus_Current como la corriente total
      _odrive_data[i].last_current = vbus.Bus_Current;
    } else {
      // fallo :(
    }
  }
}

// Obtener corriente de un ODrive
bool Rover::get_odrive_current(int odrive_id, float &current) {
  if (odrive_id < 0 || odrive_id > 3) return false;
  current = _odrive_data[odrive_id].last_current;
  return true;
}