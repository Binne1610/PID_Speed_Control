#include "interrupt_speed.h"


hw_timer_t *timer = NULL; 
volatile int16_t N_counter = 0;             
volatile uint32_t time_first_ticks = 0;    
volatile uint32_t time_last_ticks = 0;     
volatile bool first_edge_detected = false; 

// ---  1. NGẮT TÍNH TỐC ĐỘ, ĐẾM CẠNH XUNG ---
void IRAM_ATTR encoder_isr() {
    uint32_t current_time_ticks = (uint32_t)timerRead(timer); 
    if (!first_edge_detected) { time_first_ticks = current_time_ticks; first_edge_detected = true; }
    time_last_ticks = current_time_ticks;
    N_counter++;
}