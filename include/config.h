#ifndef CONFIG_H
#define CONFIG_H

#include <stddef.h>
#include <stdint.h>

// --- CẤU HÌNH PHẦN CỨNG ---
#define ENCODER_PIN             32          
#define TW_MS                   50          
#define NE_PULSES               90         
#define TIMER_DIVIDER           80          
#define ALARM_TICKS             50000       
#define TIMER_TOP_VALUE         50000       
#define TIMER_RESOLUTION_S      1E-6        

// --- THAM SỐ TÍNH TOÁN ---
const double PID_DT = (double)TW_MS / 1000.0; 
const unsigned long BAUDRATE = 115200;

// --- CẤU HÌNH PIN ---
const int potPwmOutputPin = 25;  //Kênh PWM "biến trở" Labview
const int pidOutputPin = 27;  // Kênh cho Thanh trượt
const int pidOutputPin2 = 23;  // Kênh cho Waveform 
const int analogOutReadPin = 35;
const int PIN_CYCLE = 14;  //đ ảo mỗi chu kỳ 50ms
const int PIN_RX    = 15;  // đảo khi nhận xong từ Labview
const int PIN_TX    = 13;  // đảo khi gửi xong cho Labview

// --- CẤU HÌNH LEDC (PWM) ---
const int freq = 20000;
const int ledChannelPotPwm = 1; 
const int ledChannelPidOutput = 2; 
const int ledChannelPidOutput2 = 3; 
const int resolution = 10; 
const int max_10bit = (1 << resolution) - 1; 

// --- THAM SỐ ĐỘNG CƠ ---
const double MAX_SPEED_RPM = 420.0;
const double PWM_MIN = 310.0;
const double PWM_MAX = 700.0;
// --- CHUỖI ESP32 GỬI ----
const char START_BYTE = 'S'; 
const size_t PID_DATA_SIZE = 42; 


// --- CẤU TRÚC DỮ LIỆU ---
typedef struct {
  float inputVoltage; 
  float outputVoltage;
  int potValue; 
  int outputAdcRaw;
  volatile float rpm; 
  float set_speed_feedback; 
  float pid_error;          
  float pid_integral;       
  float pid_derivative_rate;
  float pid_output_raw;     
  int pid_output_pwm_final;
} SensorData;

// --- MẪU LỌC TỐC ĐÔ ---
#define SPEED_SIZE 5 

#endif