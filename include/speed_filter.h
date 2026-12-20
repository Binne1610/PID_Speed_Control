#ifndef SPEED_FILTER_H
#define SPEED_FILTER_H

#include <Arduino.h>
#include "config.h"

float calculate_moving_average(float new_rpm);

extern float rpm_samples[SPEED_SIZE]; 
extern int sample_index;

#endif