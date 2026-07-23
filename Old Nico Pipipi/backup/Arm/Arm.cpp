/*
  Rover.cpp - Library for controlling a Rover.
  
  Created by Juan Felipe Ruiz, October 26, 2024.
  Modificado para integrar ODrives, Diciembre 2024.
*/

#include "Arm.h"
#include <Arduino.h>
#include <ODriveFlexCAN.hpp> // para wrap_can_intf
#include "ODriveEnums.h"

// Variables y callbacks globales para ODrives

// Se requiere una función global para el callback de mensajes CAN1.
static Arm* global_rover_instance = nullptr;

// Después de todos los includes
void onCanMessageODrives(const CanMsg& msg) {
  // Implementación que redirige a global_rover_instance
  if (global_rover_instance) {
    for (int i = 0; i < 2; i++) {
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
Arm::Arm() : _pwm(0x40)
{
  // Initialize steppers and linear motors during object construction
  create_steppers();
  _steppers_state = "check";
  _calibrating_steppers = false;
  _steppers_cal_state = "high";

  // Guardar instancia global para callbacks
  global_rover_instance = this;

  // Inicializar punteros odrives
  for (int i = 0; i < 2; i++) {
    _odrives[i] = nullptr;
  }
}

// Destructor
Arm::~Arm()
{
  // Clean up dynamically allocated StepperControl objects
  for (int i = 0; i < 4; i++) {
    delete _steppers[i];
  }
  
  // ODrives se destruyen automáticamente al salir si fueran dinámicos
  // Aquí ODriveCAN no se crea dinámicamente. Podríamos crearlos dinámicamente.
  for (int i = 0; i < 2; i++) {
    if (_odrives[i]) {
      delete _odrives[i];
      _odrives[i] = nullptr;
    }
  }
}

// Initialization method
void Arm::begin()
{
  // Initialize steppers
  for (int i = 0; i < 4; i++) {
    _steppers[i]->begin();
  }
  
  // Inicializar ODrives
  init_odrives();
/*
  _pwm.begin();
  _pwm.setPWMFreq(50);

  setServoCalibration(
  0,            // ID del servo
  500,          // μs para 0° (ej: -135° real)
  2500,         // μs para 270° (ej: +135° real)
  0.0,          // Ángulo mínimo lógico
  270.0         // Ángulo máximo lógico
);*/
}

// Method to create and initialize stepper motors
void Arm::create_steppers()
{
  int m1_pulse_pin  = 2;
  int m1_dir_pin    = 3;
  float m1_angle_pulse = 0.0029;

  int m2_pulse_pin  = 4;
  int m2_dir_pin    = 5;
  float m2_angle_pulse = 0.03;

  int m3_pulse_pin  = 14;
  int m3_dir_pin    = 15;
  float m3_angle_pulse = 0.0335195;

  int m4_pulse_pin  = 16;
  int m4_dir_pin    = 17;
  float m4_angle_pulse = 0.0335195;

  _steppers[0] = new StepperControl(m1_pulse_pin, m1_dir_pin, m1_angle_pulse);
  _steppers[1] = new StepperControl(m2_pulse_pin, m2_dir_pin, m2_angle_pulse);
  _steppers[2] = new StepperControl(m3_pulse_pin, m3_dir_pin, m3_angle_pulse);
  _steppers[3] = new StepperControl(m4_pulse_pin, m4_dir_pin, m4_angle_pulse);
  
}

void Arm::init_odrives() {
  // Inicializar CAN1
  _Can1.begin();
  _Can1.setBaudRate(250000);
  _Can1.setMaxMB(16);
  _Can1.enableFIFO();
  _Can1.enableFIFOInterrupt();
  _Can1.onReceive(onCanMessageODrives);

  // Crear las instancias ODrive
  _odrives[0] = new ODriveCAN(wrap_can_intf(_Can1), ODRV0_NODE_ID);
  _odrives[1] = new ODriveCAN(wrap_can_intf(_Can1), ODRV1_NODE_ID);
 
  // Registrar callbacks
  for (int i = 0; i < 2; i++) {
    _odrives[i]->onFeedback(onFeedback, &_odrive_data[i]);
    _odrives[i]->onStatus(onHeartbeat, &_odrive_data[i]);
  }

  // Esperar heartbeats de todos
  unsigned long start = millis();
  while ( (millis() - start) < 5000 ) {
    pumpEvents(_Can1);
    bool all_received = true;
    for (int i = 0; i < 2; i++) {
      if (!_odrive_data[i].received_heartbeat) {
        all_received = false;
        break;
      }
    }
    if (all_received) break;
    delay(100);
  }

  // Intentar poner todos en CLC (CLOSED_LOOP_CONTROL)
  for (int i = 0; i < 2; i++) {
    _odrives[i]->clearErrors();
    _odrives[i]->setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
  }

  delay(500);
  pumpEvents(_Can1);

  // Establecer modo de control Velocidad
  for (int i = 0; i < 2; i++) {
    _odrives[i]->setControllerMode(ODriveControlMode::CONTROL_MODE_POSITION_CONTROL, ODriveInputMode::INPUT_MODE_PASSTHROUGH);
  }

  // Inicialmente sin velocidad
  float pos_init[2] = {0,0};
  set_pos_odrives(pos_init);
}

// Set positions for steppers
void Arm::set_pos_dir_steppers(const float pos_list[4])
{
  for (int i = 0; i < 4; i++) {
    _steppers[i]->set_next_pos(pos_list[i]); 
  }
}

void Arm::update_cal_setts(const float data[3]){
  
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
void Arm::update_steppers()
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

void Arm::calibrate_steppers(){
  if (_steppers_cal_state == "delay"){

    if ((micros() - _micros) >= _calibration_delay){
      
      _steppers_cal_state = "high";
    }
  }

  else if (_steppers_cal_state == "wait"){
    if ((micros() - _micros) >= 2000){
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

void Arm::move_steppers(){
  if (_steppers_state == "check"){
    for (int i = 0; i < 4; i++) {
      _steppers_bool[i] = _steppers[i]->check_pos();
      if (_steppers_bool[i]){
        _steppers_state = "high";
      }
    }
  }

  else if (_steppers_state == "wait"){
    if ((micros() - _micros) >= 2000){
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

// Set velocities for ODrives
void Arm::set_pos_odrives(const float pos_list[2]) {
  for (int i = 0; i < 2; i++) {
    if (_odrives[i]) {
      _odrives[i]->setPosition(pos_list[i]);
    }
  }
}
/*
void Arm::calibrate_odrive(int id, float pos){
  _odrives[id]->setPosition(pos);
}
*/
// Update ODrives: llamar a pumpEvents para procesar feedback
void Arm::update_odrives() {
  //pumpEvents(_Can1);

  // Cada cierto tiempo, pedir corrientes
  /*
  if (_current_request_timer > 2000) { // cada 2s
    request_odrive_currents();
    _current_request_timer = 0;
  }
  */
}

// Obtener feedback de posición y velocidad de un ODrive
bool Arm::get_odrive_feedback(int odrive_id, float &position, float &velocity) {
  if (odrive_id < 0 || odrive_id > 1) return false;
  if (_odrive_data[odrive_id].received_feedback) {
    position = _odrive_data[odrive_id].last_feedback.Pos_Estimate;
    velocity = _odrive_data[odrive_id].last_feedback.Vel_Estimate;
    return true;
  }
  return false;
}

// Solicitar corriente a todos los ODrives y actualizar valores
void Arm::request_odrive_currents() {
  for (int i = 0; i < 2; i++) {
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
bool Arm::get_odrive_current(int odrive_id, float &current) {
  if (odrive_id < 0 || odrive_id > 1) return false;
  current = _odrive_data[odrive_id].last_current;
  return true;
}

void Arm::setServoCalibration(uint8_t servoId, uint16_t minMicros, uint16_t maxMicros, float minAngle, float maxAngle) {
  if(servoId > 15) return;
  
  _servoCal[servoId].minMicros = minMicros;
  _servoCal[servoId].maxMicros = maxMicros;
  _servoCal[servoId].minAngle = minAngle;
  _servoCal[servoId].maxAngle = maxAngle;
}

// Control por microsegundos (método base)
void Arm::setServo(uint8_t servoId, uint16_t position) {
  _pwm.writeMicroseconds(servoId, position);
}

// Control por ángulos con calibración
void Arm::setServoAngle(uint8_t servoId, float angle) {
  if(servoId > 15) return;

  // Obtener parámetros de calibración
  ServoCalibration cal = _servoCal[servoId];
  
  // Limitar ángulo al rango configurado
  angle = constrain(angle, cal.minAngle, cal.maxAngle);
  
  // Mapear ángulo a microsegundos
  uint16_t micros = static_cast<uint16_t>(
    cal.minMicros + 
    (angle - cal.minAngle) * 
    (cal.maxMicros - cal.minMicros) / 
    (cal.maxAngle - cal.minAngle)
  );
  
  setServo(servoId, micros);
}
