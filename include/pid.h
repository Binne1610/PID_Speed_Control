#ifndef PID_H
#define PID_H

#include <Arduino.h>
#include "config.h"

int calculate_pid_output(double Kp, double Ki, double Kd, double set_speed, float actual_speed, double &e_prev, double &e_integral);

extern double e_current; 
extern double e_derivative_rate_global;
extern double current_output_float; 

#endif