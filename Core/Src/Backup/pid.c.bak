
#include "pid.h"
#include "robot_config.h"

/* ================= HELPERS ================= */

static float ClampFloat(
    float value,
    float min,
    float max
)
{
    if (value < min) return min;
    if (value > max) return max;

    return value;
}

/* ================= RESET ================= */

void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}

/* ================= UPDATE ================= */

float PID_Update(
    PID_t *pid,
    float target,
    float measured,
    float dt
)
{
    if (dt <= 0.0f)
        return 0.0f;

    float error = target - measured;

    float derivative =
        (error - pid->prev_error) / dt;

    float candidate = ClampFloat(
        pid->integral + error * dt,
        -PID_INTEGRAL_LIMIT,
        PID_INTEGRAL_LIMIT
    );

    float raw =
        pid->kp * error +
        pid->ki * candidate +
        pid->kd * derivative;

    /* Anti-windup */

    if (!((raw > PID_OUTPUT_LIMIT && error > 0.0f) ||
          (raw < -PID_OUTPUT_LIMIT && error < 0.0f)))
    {
        pid->integral = candidate;
    }

    raw =
        pid->kp * error +
        pid->ki * pid->integral +
        pid->kd * derivative;

    pid->output = ClampFloat(
        raw,
        -PID_OUTPUT_LIMIT,
        PID_OUTPUT_LIMIT
    );

    pid->prev_error = error;

    return pid->output;
}
