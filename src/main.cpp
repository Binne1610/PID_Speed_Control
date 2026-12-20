// Hoàn thành (code có thêm test 50ms) - ESP-IDF

#include <cmath>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
#include "driver/gptimer.h"
#include "esp_adc/adc_oneshot.h"
#else
#include "driver/timer.h"
#include "driver/adc.h"
#endif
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
static TaskHandle_t main_task_handle = NULL;
float final_rpm = 0.0;      

// ---  BIẾN LỌC TỐC ĐỘ ---  
float rpm_samples[SPEED_SIZE]; 
int sample_index = 0;   

// ---  BIẾN ĐỌC ĐIỆN ÁP ---
int potValue = 0; 
float inputVoltage = 0.0f; 
float outputVoltage = 0.0f;
int analogOutRaw = 0;
int potPin = 0;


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

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static adc_oneshot_unit_handle_t adc1_handle = NULL;
#endif

// ====================
// III. HÀM XỬ LÝ
// ====================

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static bool IRAM_ATTR onTimer(gptimer_handle_t timer_handle, const gptimer_alarm_event_data_t *edata, void *user_ctx) {
    BaseType_t high_task_awoken = pdFALSE;
    tw_period_complete = true;
    if (main_task_handle != NULL) {
        vTaskNotifyGiveFromISR(main_task_handle, &high_task_awoken);
    }
    return (high_task_awoken == pdTRUE);
}
#else
static bool IRAM_ATTR onTimer(void *args) {
    BaseType_t high_task_awoken = pdFALSE;
    tw_period_complete = true;
    if (main_task_handle != NULL) {
        vTaskNotifyGiveFromISR(main_task_handle, &high_task_awoken);
    }
    return (high_task_awoken == pdTRUE);
}
#endif

static inline void ledc_write_duty(int channel, uint32_t duty) {
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)channel, duty);
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)channel);
}

static inline void toggle_gpio(int pin) {
    gpio_set_level((gpio_num_t)pin, !gpio_get_level((gpio_num_t)pin));
}

// ---  1. NGẮT TÍNH TỐC ĐỘ, ĐẾM CẠNH XUNG --- (interrupt_speed.cpp)

// ---  2. TÍNH TỐC ĐỘ --- (calculate_speed.cpp)

// ---  3. HÀM PID --- (pid.cpp)

// ---  4. BỘ LỌC TỐC ĐỘ --- (speed_filter.cpp)



// ====================
// IV. KHỞI TẠO & VÒNG LẶP CHÍNH
// ====================

static void init_uart(void) {
    esp_log_level_set("*", ESP_LOG_NONE);

    uart_config_t uart_config = {};
    uart_config.baud_rate = BAUDRATE;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    uart_config.source_clk = UART_SCLK_DEFAULT;
#else
    uart_config.source_clk = UART_SCLK_APB;
#endif

    uart_driver_install(UART_NUM_0, 1024, 1024, 0, NULL, 0);
    uart_param_config(UART_NUM_0, &uart_config);
    uart_set_pin(UART_NUM_0, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void init_timer_50ms(void) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    gptimer_config_t timer_config = {};
    timer_config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timer_config.direction = GPTIMER_COUNT_UP;
    timer_config.resolution_hz = 1000000; // 1 MHz (1 tick = 1 us)
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &timer));

    gptimer_alarm_config_t alarm_config = {};
    alarm_config.reload_count = 0;
    alarm_config.alarm_count = ALARM_TICKS;
    alarm_config.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm_config));

    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = onTimer;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));

    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
#else
    timer_config_t timer_config = {};
    timer_config.divider = TIMER_DIVIDER;
    timer_config.counter_dir = TIMER_COUNT_UP;
    timer_config.counter_en = TIMER_PAUSE;
    timer_config.alarm_en = TIMER_ALARM_EN;
    timer_config.auto_reload = TIMER_AUTORELOAD_EN;
    ESP_ERROR_CHECK(timer_init(SPEED_TIMER_GROUP, SPEED_TIMER_IDX, &timer_config));
    ESP_ERROR_CHECK(timer_set_counter_value(SPEED_TIMER_GROUP, SPEED_TIMER_IDX, 0));
    ESP_ERROR_CHECK(timer_set_alarm_value(SPEED_TIMER_GROUP, SPEED_TIMER_IDX, ALARM_TICKS));
    ESP_ERROR_CHECK(timer_enable_intr(SPEED_TIMER_GROUP, SPEED_TIMER_IDX));
    ESP_ERROR_CHECK(timer_isr_callback_add(SPEED_TIMER_GROUP, SPEED_TIMER_IDX, onTimer, NULL, 0));
    ESP_ERROR_CHECK(timer_start(SPEED_TIMER_GROUP, SPEED_TIMER_IDX));
#endif
}

static void init_gpio(void) {
    gpio_config_t enc_conf = {};
    enc_conf.pin_bit_mask = (1ULL << ENCODER_PIN);
    enc_conf.mode = GPIO_MODE_INPUT;
    enc_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    enc_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    enc_conf.intr_type = GPIO_INTR_ANYEDGE;
    ESP_ERROR_CHECK(gpio_config(&enc_conf));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)ENCODER_PIN, encoder_isr, NULL));

    // Dành cho Test giao tiếp 50ms
    gpio_config_t out_conf = {};
    out_conf.pin_bit_mask = (1ULL << PIN_CYCLE) | (1ULL << PIN_RX) | (1ULL << PIN_TX);
    out_conf.mode = GPIO_MODE_INPUT_OUTPUT;
    out_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    out_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    out_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&out_conf));
}

static void init_ledc(void) {
    ledc_timer_config_t ledc_timer = {};
    ledc_timer.speed_mode = LEDC_HIGH_SPEED_MODE;
    ledc_timer.duty_resolution = (ledc_timer_bit_t)resolution;
    ledc_timer.timer_num = LEDC_TIMER_0;
    ledc_timer.freq_hz = freq;
    ledc_timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    const int channels[3] = {ledChannelPotPwm, ledChannelPidOutput, ledChannelPidOutput2};
    const int pins[3] = {potPwmOutputPin, pidOutputPin, pidOutputPin2};
    const uint32_t init_duties[3] = {0, (uint32_t)max_10bit, (uint32_t)max_10bit};

    for (int i = 0; i < 3; i++) {
        ledc_channel_config_t ch_conf = {};
        ch_conf.gpio_num = pins[i];
        ch_conf.speed_mode = LEDC_HIGH_SPEED_MODE;
        ch_conf.channel = (ledc_channel_t)channels[i];
        ch_conf.intr_type = LEDC_INTR_DISABLE;
        ch_conf.timer_sel = LEDC_TIMER_0;
        ch_conf.duty = init_duties[i];
        ch_conf.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));
    }
}

static void init_adc(void) {
    // GPIO 35 tương ứng ADC1_CHANNEL_7 trên ESP32
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    adc_oneshot_unit_init_cfg_t init_config1 = {};
    init_config1.unit_id = ADC_UNIT_1;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_chan_cfg_t config = {};
    config.bitwidth = ADC_BITWIDTH_12;
    config.atten = ADC_ATTEN_DB_12;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_7, &config));
#else
    ESP_ERROR_CHECK(adc1_config_width(ADC_WIDTH_BIT_12));
    ESP_ERROR_CHECK(adc1_config_channel_atten(ADC1_CHANNEL_7, ADC_ATTEN_DB_11));
#endif
}

static int read_analog_out_raw(void) {
    int raw = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    adc_oneshot_read(adc1_handle, ADC_CHANNEL_7, &raw);
#else
    raw = adc1_get_raw(ADC1_CHANNEL_7);
#endif
    return raw;
}

extern "C" void app_main(void) {
    main_task_handle = xTaskGetCurrentTaskHandle();

    init_uart();
    init_timer_50ms();
    init_gpio();
    init_ledc();
    init_adc();

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (tw_period_complete) {
            toggle_gpio(PIN_CYCLE);

            // --- 1. NHẬN DỮ LIỆU LABVIEW ---
            size_t available_bytes = 0;
            uart_get_buffered_data_len(UART_NUM_0, &available_bytes);
            if (available_bytes >= PID_DATA_SIZE) {
                int bytesRead = uart_read_bytes(UART_NUM_0, receiveBuffer, PID_DATA_SIZE, pdMS_TO_TICKS(10));
                if (bytesRead == (int)PID_DATA_SIZE) {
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

                    toggle_gpio(PIN_RX);
                }
            }

            // --- 2. TÍNH TOÁN ---
            float raw_rpm = calculate_speed(); 
            final_rpm = calculate_moving_average(raw_rpm); 
            //potValue = ...;  //dành cho biến trở real trong test cũ, ko sử dụng nữa
            inputVoltage = (0.000808f * potValue) - 0.012326f; 
            analogOutRaw = read_analog_out_raw();
            outputVoltage = (analogOutRaw * 0.000770) + 0.126775;

            // --- 3. SO SÁNH CHỌN BỘ PID VÀ CHÂN PWM ĐỂ XUẤT XUNG ---
            if (receivedSetSpeed > 0) {
                internalSetSpeed = receivedSetSpeed;
                // Tính toán cho bộ 1 (Chân 27)
                pid_output_pwm = calculate_pid_output(internalKp, internalKi, internalKd, internalSetSpeed, final_rpm, e_prev1, e_integral1);
                ledc_write_duty(ledChannelPidOutput, pid_output_pwm); 
                ledc_write_duty(ledChannelPidOutput2, max_10bit); // Tắt chân 23
            } 
            else {
                internalSetSpeed = receivedWaveformSetSpeed;
                // Tính toán cho bộ 2 (Chân 23)
                pid_output_pwm = calculate_pid_output(internalKp, internalKi, internalKd, internalSetSpeed, final_rpm, e_prev2, e_integral2);
                ledc_write_duty(ledChannelPidOutput2, pid_output_pwm);
                ledc_write_duty(ledChannelPidOutput, max_10bit); // Tắt chân 27
            }

            ledc_write_duty(ledChannelPotPwm, internalPotRaw);

            // --- 4. GỬI DỮ LIỆU HỒI TIẾP ---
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

            uart_write_bytes(UART_NUM_0, &START_BYTE, 1);
            uart_write_bytes(UART_NUM_0, (const char *)&dataPacket, sizeof(dataPacket));

            toggle_gpio(PIN_TX);

            tw_period_complete = false;
        }
    }
}
