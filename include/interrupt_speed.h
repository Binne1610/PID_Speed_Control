#ifndef INTERRUPT_SPEED_H
#define INTERRUPT_SPEED_H

#include <Arduino.h>
#include "config.h"

void IRAM_ATTR encoder_isr();


extern hw_timer_t *timer;
extern volatile int16_t N_counter;
extern volatile uint32_t time_first_ticks;
extern volatile uint32_t time_last_ticks;
extern volatile bool first_edge_detected;

#endif