
// Hoàn thành (code có thêm test 50ms)

#include <Arduino.h>
#include <cmath> 
#include <driver/gpio.h> 
#include <esp_attr.h>    
#include <string.h> 
#include "config.h"
#include "interrupt_speed.h"
#include "calculate_speed.h"
#include "pid.h"
#include "speed_filter.h"

// ======================================
// I. CẤU HÌNH PHẦN CỨNG & THAM SỐ CHUNG (config.h)
// ======================================

// ====================
// II. KHAI BÁO BIẾN 
// ====================

volatile bool tw_period_complete = false;  
float final_rpm = 0.0;      

// ---  BIẾN LỌC TỐC ĐỘ ---  
float rpm_samples[SPEED_SIZE]; 
int sample_index = 0;   

// ---  BIẾN ĐỌC ĐIỆN ÁP ---
int potValue; 
float inputVoltage; 
float outputVoltage;
int analogOutRaw;
int potPin;


// ---  BIẾN DỮ LIỆU NHẬN TỪ LABVIEW ---
int16_t receivedPotRaw = 0;         
double receivedSetSpeed = 0.0;      
double receivedKp = 0.0;            
double receivedKi = 0.0;            
double receivedKd = 0.0;          
double receivedWaveformSetSpeed = 0.0; 

int internalPotRaw = 0; 
double internalSetSpeed = 0.0;
double internalKp = 0.0;
double internalKi = 0.0;
double internalKd = 0.0;

// ---  BIẾN PID ---
double e_prev1 = 0.0, e_integral1 = 0.0;
double e_prev2 = 0.0, e_integral2 = 0.0;
double e_current = 0.0; 
double e_derivative_rate_global = 0.0;
double current_output_float = 0.0; 

int pid_output_pwm = 0; 

uint8_t receiveBuffer[PID_DATA_SIZE]; 
SensorData dataPacket;

// ====================
// III. HÀM XỬ LÝ
// ====================

void IRAM_ATTR onTimer() { tw_period_complete = true; }

// ---  1. NGẮT TÍNH TỐC ĐỘ, ĐẾM CẠNH XUNG --- (interrupt_speed.cpp)

// ---  2. TÍNH TỐC ĐỘ --- (calculate_speed.cpp)

// ---  3. HÀM PID --- (pid.cpp)

// ---  4. BỘ LỌC TỐC ĐỘ --- (speed_filter.cpp)



// ====================
// IV. SETUP VÀ LOOP
// ====================

void setup() {
  Serial.begin(BAUDRATE);
  Serial.setTimeout(10); 
  
  timer = timerBegin(0, TIMER_DIVIDER, true); 
  timerAttachInterrupt(timer, &onTimer, true); 
  timerAlarmWrite(timer, ALARM_TICKS, true); 
  timerAlarmEnable(timer); 

  pinMode(ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoder_isr, CHANGE); 

  ledcSetup(ledChannelPotPwm, freq, resolution);
  ledcAttachPin(potPwmOutputPin, ledChannelPotPwm); 
  ledcSetup(ledChannelPidOutput, freq, resolution); 
  ledcAttachPin(pidOutputPin, ledChannelPidOutput); 
  ledcSetup(ledChannelPidOutput2, freq, resolution); 
  ledcAttachPin(pidOutputPin2, ledChannelPidOutput2); 
  

  // Dành cho Test giao tiếp 50ms 
  pinMode(PIN_CYCLE, OUTPUT);
  pinMode(PIN_RX, OUTPUT);
  pinMode(PIN_TX, OUTPUT);
  //

  ledcWrite(ledChannelPotPwm, 0); 
  ledcWrite(ledChannelPidOutput, max_10bit); 
  ledcWrite(ledChannelPidOutput2, max_10bit); 
}

void loop() {
  if (tw_period_complete) {
    digitalWrite(PIN_CYCLE, !digitalRead(PIN_CYCLE));
    // --- 1. NHẬN DỮ LIỆU LABVIEW ---
        if (Serial.available() >= PID_DATA_SIZE) {
            size_t bytesRead = Serial.readBytes(receiveBuffer, PID_DATA_SIZE);
            if (bytesRead == PID_DATA_SIZE) {
                memcpy(&receivedPotRaw, &receiveBuffer[0], sizeof(int16_t)); 
                memcpy(&receivedWaveformSetSpeed, &receiveBuffer[2], sizeof(double)); 
                memcpy(&receivedKp, &receiveBuffer[10], sizeof(double)); 
                memcpy(&receivedKi, &receiveBuffer[18], sizeof(double)); 
                memcpy(&receivedKd, &receiveBuffer[26], sizeof(double)); 
                memcpy(&receivedSetSpeed, &receiveBuffer[34], sizeof(double));

                internalPotRaw = receivedPotRaw;
                internalKp = receivedKp;
                internalKi = receivedKi;
                internalKd = receivedKd;

                digitalWrite(PIN_RX, !digitalRead(PIN_RX));
            }
        }
        
        // --- 2. TÍNH TOÁN ---
        float raw_rpm = calculate_speed(); 
        final_rpm = calculate_moving_average(raw_rpm); 
        //potValue = analogRead(potPin);  //dành cho biến trở real trong test cũ, ko sử dụng nữa
        inputVoltage = (0.000808f * potValue) - 0.012326f; 
        analogOutRaw = analogRead(analogOutReadPin);
        outputVoltage = (analogOutRaw * 0.000770) + 0.126775;
        
        // --- 3. SO SÁNH CHỌN BỘ PID VÀ CHÂN PWM ĐỂ XUẤT XUNG ---
        if (receivedSetSpeed > 0) {
            internalSetSpeed = receivedSetSpeed;
            // Tính toán cho bộ 1 (Chân 27)
            pid_output_pwm = calculate_pid_output(internalKp, internalKi, internalKd, internalSetSpeed, final_rpm, e_prev1, e_integral1);
            ledcWrite(ledChannelPidOutput, pid_output_pwm); 
            ledcWrite(ledChannelPidOutput2, max_10bit); // Tắt chân 23
        } 
        else {
            internalSetSpeed = receivedWaveformSetSpeed;
            // Tính toán cho bộ 2 (Chân 23)
            pid_output_pwm = calculate_pid_output(internalKp, internalKi, internalKd, internalSetSpeed, final_rpm, e_prev2, e_integral2);
            ledcWrite(ledChannelPidOutput2, pid_output_pwm);
            ledcWrite(ledChannelPidOutput, max_10bit); // Tắt chân 27
        }

        ledcWrite(ledChannelPotPwm, internalPotRaw);

        // --- 4.GỬI DỮ LIỆU HỒI TIẾP  ---
        dataPacket.set_speed_feedback = (float)internalSetSpeed; 
        dataPacket.pid_error = (float)e_current; 
        dataPacket.pid_integral = (float)((receivedSetSpeed > 0) ? e_integral1 : e_integral2);
        dataPacket.pid_derivative_rate = (float)e_derivative_rate_global;
        dataPacket.pid_output_raw = (float)current_output_float;
        dataPacket.pid_output_pwm_final = pid_output_pwm;

        dataPacket.inputVoltage = inputVoltage; 
        dataPacket.outputVoltage = outputVoltage;
        dataPacket.potValue = potValue;   //dành cho biến trở real trong test cũ, ko sử dụng nữa
        dataPacket.outputAdcRaw = analogOutRaw;
        dataPacket.rpm = final_rpm; 

        Serial.write(START_BYTE);
        Serial.write((uint8_t *)&dataPacket, sizeof(dataPacket));

        digitalWrite(PIN_TX, !digitalRead(PIN_TX));
    
        tw_period_complete = false;
  }
}



