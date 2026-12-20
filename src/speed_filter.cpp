#include "speed_filter.h"

// ---  4. BỘ LỌC TỐC ĐỘ MOVING AVERAGE LẤY 5 MẪU ---
float calculate_moving_average(float new_rpm) {
    rpm_samples[sample_index] = new_rpm;
    sample_index = (sample_index + 1) % SPEED_SIZE;
    float sum = 0.0;
    for (int i = 0; i < SPEED_SIZE; i++) sum += rpm_samples[i];
    return sum / (float)SPEED_SIZE;
}

