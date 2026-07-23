/*

  StepperControl.h - Library for control a stepper motor.

  Created by Juan Felipe Ruiz, October 15, 2024.


*/

#ifndef StepperControl_h

#define StepperControl_h


#include "Arduino.h"


class StepperControl

{

  public:

    StepperControl(int pulse_pin, int dir_pin, float angle_pulse);

    void begin();

    void set_dir(int dir);

    void set_next_pos(float angle);

    void set_current_pos();

    bool check_pos();

    void high();

    void low();

    void high_cal(float speed);
    
    float get_pos();

    void move_stepper();

    void set_pulse_delay(int p_delay);

    float _current_pos;

  private:

    int _pulse_pin;
    int _dir_pin;
    bool _dir_pin_state;
    int _mode_dir;
    float _next_pos;
    
    float _angle_pulse;
    int _dir_pin_status;
    int _last_dir;

    String _stepper_state;
    String _stepper_prev_state;
    bool _stepper_bool;
    unsigned long _micros;

    unsigned long _pulse_delay;

};


#endif
