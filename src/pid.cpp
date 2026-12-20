#include "pid.h"
#include <cmath>

double e_current = 0.0; 
double e_derivative_rate_global = 0.0;
double current_output_float = 0.0; 

// ---  3. PID ---
int calculate_pid_output(double Kp, double Ki, double Kd, double set_speed, float actual_speed, double &e_prev, double &e_integral) {
    // Chuẩn hóa tốc độ về khoảng 0-1
    double set_speed_norm = set_speed / MAX_SPEED_RPM;
    double actual_speed_norm = (double)actual_speed / MAX_SPEED_RPM;
    double e = set_speed_norm - actual_speed_norm;
    e_current = e; 

    // Nếu vận tốc đặt bằng 0, reset
    if (set_speed <= 0.0) {
        e_integral = 0.0; 
        e_prev = 0.0; 
        current_output_float = 0.0;
        return max_10bit; 
    }
    
    e_integral += e; 
    if (e_integral * Ki > 1.0) e_integral = 1.0 / Ki;
    if (e_integral * Ki < 0.0) e_integral = 0.0;

    double e_derivative_rate = (e - e_prev) / PID_DT;
    e_derivative_rate_global = e_derivative_rate;
    
    double output_norm = (Kp * e) + (Ki * e_integral) + (Kd * e_derivative_rate); 
    
    // Giới hạn đầu ra trong khoảng 0-1
    if (output_norm > 1.0) output_norm = 1.0;
    if (output_norm < 0.0) output_norm = 0.0;
    
    current_output_float = output_norm; 
    e_prev = e;

    // Quy đổi từ 0-1 sang giá trị PWM
    double output_pwm_raw = PWM_MIN + (output_norm * (PWM_MAX - PWM_MIN));
    return max_10bit - (int)round(output_pwm_raw); 
}