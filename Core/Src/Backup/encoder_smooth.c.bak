
#include "encoder_smooth.h"

/* ================= GLOBAL ================= */

volatile EncoderSmooth_t encoder_smooth[MOTOR_COUNT];

/* ================= RESET ================= */

void EncoderSmooth_Reset(uint8_t motor)
{
    if (motor >= MOTOR_COUNT)
        return;

    volatile EncoderSmooth_t *e =
        &encoder_smooth[motor];

    for (uint8_t i = 0;
         i < ENCODER_SMOOTH_WINDOW_SIZE;
         i++)
    {
        e->delta_history[i] = 0;
        e->dt_history[i] = 0;
    }

    e->index = 0;
    e->count = 0;

    e->window_sum = 0;
    e->window_dt_ms = 0;

    e->raw_mps = 0.0f;
    e->window_mps = 0.0f;
    e->filtered_mps = 0.0f;

    e->raw_rpm = 0.0f;
    e->window_rpm = 0.0f;
    e->filtered_rpm = 0.0f;

    e->sample_count = 0;
    e->last_dt_ms = 0;
    e->max_dt_ms = 0;
    e->overrun_count = 0;
}

/* ================= RESET ALL ================= */

void EncoderSmooth_ResetAll(void)
{
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        EncoderSmooth_Reset(i);
    }
}

/* ================= UPDATE ================= */

float EncoderSmooth_Update(
    uint8_t motor,
    int32_t delta,
    uint32_t dt_ms
)
{
    if (motor >= MOTOR_COUNT)
        return 0.0f;

    volatile EncoderSmooth_t *e =
        &encoder_smooth[motor];

    if (dt_ms == 0U)
        return e->filtered_mps;

    /* ================= TIMING ================= */

    e->last_dt_ms = dt_ms;

    if (dt_ms > e->max_dt_ms)
        e->max_dt_ms = dt_ms;

    if (dt_ms > CONTROL_PERIOD_MS + 2U)
        e->overrun_count++;

    float dt_s = (float)dt_ms * 0.001f;

    /* ================= RAW SPEED ================= */

    e->raw_mps =
        ((float)delta * METER_PER_COUNT) / dt_s;

    e->raw_rpm =
        ((float)delta * 60.0f) /
        (ENCODER_COUNT_PER_REV * dt_s);

    /* ================= SLIDING WINDOW ================= */

    uint8_t index = e->index;

    e->window_sum -= e->delta_history[index];
    e->window_dt_ms -= e->dt_history[index];

    e->delta_history[index] = delta;
    e->dt_history[index] = dt_ms;

    e->window_sum += delta;
    e->window_dt_ms += dt_ms;

    e->index =
        (uint8_t)((index + 1U) %
                  ENCODER_SMOOTH_WINDOW_SIZE);

    if (e->count < ENCODER_SMOOTH_WINDOW_SIZE)
        e->count++;

    /* ================= WINDOW SPEED ================= */

    if (e->window_dt_ms > 0U)
    {
        float window_dt_s =
            (float)e->window_dt_ms * 0.001f;

        e->window_mps =
            ((float)e->window_sum * METER_PER_COUNT) /
            window_dt_s;

        e->window_rpm =
            ((float)e->window_sum * 60.0f) /
            (ENCODER_COUNT_PER_REV * window_dt_s);
    }

    /* ================= LOW-PASS FILTER ================= */

    /*
     * Alpha = 0.25 for nominal 10 ms sampling.
     * Adjust alpha when sample dt changes.
     */

    float alpha = ENCODER_SMOOTH_ALPHA;

    if (dt_ms != CONTROL_PERIOD_MS)
    {
        float keep = 1.0f - ENCODER_SMOOTH_ALPHA;
        uint32_t whole = dt_ms / CONTROL_PERIOD_MS;
        uint32_t remain = dt_ms % CONTROL_PERIOD_MS;

        float effective_keep = 1.0f;

        for (uint32_t i = 0; i < whole; i++)
        {
            effective_keep *= keep;
        }

        if (remain > 0U)
        {
            float fraction =
                (float)remain / (float)CONTROL_PERIOD_MS;

            effective_keep *=
                1.0f - ENCODER_SMOOTH_ALPHA * fraction;
        }

        alpha = 1.0f - effective_keep;
    }

    e->filtered_mps +=
        alpha *
        (e->window_mps - e->filtered_mps);

    e->filtered_rpm +=
        alpha *
        (e->window_rpm - e->filtered_rpm);

    /* ================= ZERO SPEED DETECTION ================= */

    /*
     * Force measured speed to exactly zero
     * only if all samples in the sliding
     * window have zero encoder delta.
     *
     * This prevents residual tiny floating-
     * point values after the wheel stops.
     */

    uint8_t stopped = 1U;

    if (e->count < ENCODER_SMOOTH_WINDOW_SIZE)
    {
        stopped = 0U;
    }
    else
    {
        for (uint8_t i = 0;
             i < ENCODER_SMOOTH_WINDOW_SIZE;
             i++)
        {
            if (e->delta_history[i] != 0)
            {
                stopped = 0U;
                break;
            }
        }
    }

    if (stopped)
    {
        e->raw_mps = 0.0f;
        e->window_mps = 0.0f;
        e->filtered_mps = 0.0f;

        e->raw_rpm = 0.0f;
        e->window_rpm = 0.0f;
        e->filtered_rpm = 0.0f;
    }

    /* ================= SAMPLE COUNT ================= */

    e->sample_count++;

    return e->filtered_mps;
}
