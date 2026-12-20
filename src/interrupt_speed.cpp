#include "interrupt_speed.h"

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
gptimer_handle_t timer = NULL;
#endif
volatile int16_t N_counter = 0;             
volatile uint32_t time_first_ticks = 0;    
volatile uint32_t time_last_ticks = 0;     
volatile bool first_edge_detected = false; 

// ---  1. NGẮT TÍNH TỐC ĐỘ, ĐẾM CẠNH XUNG ---
void IRAM_ATTR encoder_isr(void *arg) {
    uint64_t raw_count = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    gptimer_get_raw_count(timer, &raw_count);
#else
    raw_count = timer_group_get_counter_value_in_isr(SPEED_TIMER_GROUP, SPEED_TIMER_IDX);
#endif
    uint32_t current_time_ticks = (uint32_t)raw_count;
    if (!first_edge_detected) { time_first_ticks = current_time_ticks; first_edge_detected = true; }
    time_last_ticks = current_time_ticks;
    N_counter++;
}