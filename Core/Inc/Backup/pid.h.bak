
#ifndef PID_H
#define PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;

    float integral;
    float prev_error;
    float output;

} PID_t;

void PID_Reset(PID_t *pid);

float PID_Update(
    PID_t *pid,
    float target,
    float measured,
    float dt
);

#endif
