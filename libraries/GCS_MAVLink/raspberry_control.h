#pragma once
#include <stdint.h>

typedef struct {
    uint32_t timestamp_ms;
    float roll_correction;
    float pitch_correction;
    float marker_distance;
    float marker_size;
    uint8_t target_system;
    uint8_t target_component;
    uint8_t state;
} raspberry_control_t;