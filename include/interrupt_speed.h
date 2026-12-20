#ifndef INTERRUPT_SPEED_H
#define INTERRUPT_SPEED_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_attr.h"
#include "esp_idf_version.h"
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
#include "driver/gptimer.h"
#else
#include "driver/timer.h"
#define SPEED_TIMER_GROUP TIMER_GROUP_0
#define SPEED_TIMER_IDX   TIMER_0
#endif
#include "config.h"

void IRAM_ATTR encoder_isr(void *arg);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
extern gptimer_handle_t timer;
#endif
extern volatile int16_t N_counter;
extern volatile uint32_t time_first_ticks;
extern volatile uint32_t time_last_ticks;
extern volatile bool first_edge_detected;

#endif