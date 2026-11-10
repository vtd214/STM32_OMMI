
#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include "tim.h"
#include "pid.h"
#include "robot_config.h"

#include <stdint.h>

/* ================= MOTOR STRUCT ================= */

typedef struct
{
    const char *name;

    TIM_HandleTypeDef *lpwm_htim;
    uint32_t lpwm_channel;

    TIM_HandleTypeDef *rpwm_htim;
    uint32_t rpwm_channel;

    GPIO_TypeDef *en_port;
    uint16_t en_pin;

    TIM_HandleTypeDef *encoder_htim;

    int motor_sign;
    int encoder_sign;

    int current_pwm;
    int min_pwm_run;

    uint32_t encoder_last_count;
    int32_t encoder_delta;
    int64_t encoder_total_count;

    float speed_mps;
    float speed_raw_mps;

    float target_speed_mps;
    float command_speed_mps;

    PID_t pid;

} Motor_t;

/* ================= GLOBAL MOTORS ================= */

extern Motor_t motors[MOTOR_COUNT];

/* ================= MOTOR OUTPUT ================= */

void Motor_Enable(Motor_t *motor);
void Motor_Disable(Motor_t *motor);

void Motor_PWM_Start(Motor_t *motor);
void Motor_SetPWM(Motor_t *motor, int pwm);
void Motor_Stop(Motor_t *motor);

void Motors_PWM_InitAll(void);
void Motors_StopAll(void);

/* ================= ENCODER ================= */

void Encoder_Reset(Motor_t *motor);
void Encoders_InitAll(void);

int32_t Encoder_ReadDelta(Motor_t *motor);
float Encoder_DeltaToMPS(int32_t delta);

void Encoders_UpdateAll(void);

/*
 * Encoder Timing V3.2:
 * Shared sampling timer for WATCHDOG mode.
 */
void Motors_EncoderUpdateOnly(void);

/* ================= TARGET ================= */

void Motor_SetTargetSpeed(
    Motor_t *motor,
    float target_speed_mps
);

void Motors_SetTargetSpeedAll(float speed_mps);

void Motors_SetTargetSpeeds(
    float m1,
    float m2,
    float m3,
    float m4
);

/* ================= PID CONTROL ================= */

void Motors_ControlUpdateAll(void);

/* ================= DEBUG ================= */

void Motors_DebugUpdate(void);

extern volatile int debug_pwm_m1;
extern volatile int debug_pwm_m2;
extern volatile int debug_pwm_m3;
extern volatile int debug_pwm_m4;

extern volatile float debug_speed_m1;
extern volatile float debug_speed_m2;
extern volatile float debug_speed_m3;
extern volatile float debug_speed_m4;

extern volatile float debug_target_m1;
extern volatile float debug_target_m2;
extern volatile float debug_target_m3;
extern volatile float debug_target_m4;

extern volatile int64_t debug_total_m1;
extern volatile int64_t debug_total_m2;
extern volatile int64_t debug_total_m3;
extern volatile int64_t debug_total_m4;

/* ================= ENCODER TIMING DEBUG ================= */

extern volatile uint32_t debug_encoder_dt_ms;
extern volatile uint32_t debug_encoder_samples;
extern volatile uint32_t debug_encoder_late;
extern volatile uint32_t debug_encoder_max_dt_ms;

/* ================= FEEDFORWARD DEBUG ================= */

extern volatile float debug_ff_m1;
extern volatile float debug_ff_m2;
extern volatile float debug_ff_m3;
extern volatile float debug_ff_m4;

/* ================= PID DEBUG ================= */

extern volatile float debug_pid_m1;
extern volatile float debug_pid_m2;
extern volatile float debug_pid_m3;
extern volatile float debug_pid_m4;

/* ================= PWM DEBUG ================= */

extern volatile float debug_pwm_command_m1;
extern volatile float debug_pwm_command_m2;
extern volatile float debug_pwm_command_m3;
extern volatile float debug_pwm_command_m4;

extern volatile uint8_t debug_pwm_saturated[MOTOR_COUNT];

extern volatile uint32_t
    debug_pwm_saturation_count[MOTOR_COUNT];

#endif /* MOTOR_H */
