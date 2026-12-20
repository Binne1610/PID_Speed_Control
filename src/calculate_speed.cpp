#include "calculate_speed.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath> 

static portMUX_TYPE speed_spinlock = portMUX_INITIALIZER_UNLOCKED;

//---  2. TÍNH TỐC ĐỘ ---
float calculate_speed() {
    portENTER_CRITICAL(&speed_spinlock);
    int16_t N = N_counter; 
    uint32_t first = time_first_ticks; 
    uint32_t last = time_last_ticks;
    
    N_counter = 0; 
    first_edge_detected = false;
    portEXIT_CRITICAL(&speed_spinlock);

    uint32_t period_ticks = 0; 
    float current_rpm = 0.0;

    //  Tính toán RPM nếu có ít nhất 2 cạnh xung trong 50ms
    if (N > 1) {
        period_ticks = (last < first) ? (TIMER_TOP_VALUE - first + last) : (last - first); //T0
        
        if (period_ticks > 0) {
            float T0 = (float)period_ticks * TIMER_RESOLUTION_S;
            current_rpm = (float)fabs(N - 1) * 60.0 / (T0 * (float)NE_PULSES);
            
            if (current_rpm < 10.0) current_rpm = 0.0; 
        }
    }
    return current_rpm;
}

