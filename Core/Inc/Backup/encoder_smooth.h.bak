
#ifndef ENCODER_SMOOTH_H
#define ENCODER_SMOOTH_H

#include <stdint.h>
#include "robot_config.h"

/* ================= CONFIG ================= */

#define ENCODER_SMOOTH_WINDOW_SIZE  5U
#define ENCODER_SMOOTH_ALPHA      0.25f

/* ================= STRUCT ================= */

typedef struct
{
    int32_t delta_history[ENCODER_SMOOTH_WINDOW_SIZE];
    uint32_t dt_history[ENCODER_SMOOTH_WINDOW_SIZE];

    uint8_t index;
    uint8_t count;

    int64_t window_sum;
    uint32_t window_dt_ms;

    float raw_mps;
    float window_mps;
    float filtered_mps;

    float raw_rpm;
    float window_rpm;
    float filtered_rpm;

    uint32_t sample_count;
    uint32_t last_dt_ms;
    uint32_t max_dt_ms;
    uint32_t overrun_count;

} EncoderSmooth_t;

/* ================= GLOBAL ================= */

extern volatile EncoderSmooth_t encoder_smooth[MOTOR_COUNT];

/* ================= FUNCTIONS ================= */

void EncoderSmooth_Reset(uint8_t motor);
void EncoderSmooth_ResetAll(void);

float EncoderSmooth_Update(
    uint8_t motor,
    int32_t delta,
    uint32_t dt_ms
);

#endif /* ENCODER_SMOOTH_H */
