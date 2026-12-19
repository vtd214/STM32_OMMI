
#include "motor.h"
#include "encoder_smooth.h"
#include "robot_config.h"

#include <stdint.h>

/* ================= HELPERS ================= */

static float ClampFloat(float x, float min, float max)
{
    if (x < min) return min;
    if (x > max) return max;

    return x;
}

static int ClampInt(int x, int min, int max)
{
    if (x < min) return min;
    if (x > max) return max;

    return x;
}

static float RampFloat(
    float current,
    float target,
    float step
)
{
    if (current < target)
    {
        current += step;

        if (current > target)
            current = target;
    }
    else if (current > target)
    {
        current -= step;

        if (current < target)
            current = target;
    }

    return current;
}

float SpeedToPWM(float speed_mps) {
	if (speed_mps == 0.0f) {
		return 0.0f;
	}

	float abs_speed = (speed_mps < 0) ? -speed_mps : speed_mps;
	float pwm_out = (abs_speed / TARGET_SPEED_LIMIT_MPS) * (PWM_FF_M1_K - PWM_FF_M1_OFFSET) + PWM_FF_M1_OFFSET;
	return (speed_mps < 0) ? -pwm_out : pwm_out;
}

/* ================= MOTOR MAPPING ================= */

/*
 * M1 FRONT LEFT:
 * LPWM PA8   TIM1 CH1
 * RPWM PB14  TIM1 CH2N
 * EN   PC13
 * ENC  TIM2
 *
 * M2 FRONT RIGHT:
 * LPWM PB15  TIM1 CH3N
 * RPWM PA11  TIM1 CH4
 * EN   PC14
 * ENC  TIM3
 *
 * M3 REAR LEFT:
 * LPWM PA2   TIM9 CH1
 * RPWM PA3   TIM9 CH2
 * EN   PC15
 * ENC  TIM4
 *
 * M4 REAR RIGHT:
 * LPWM PB8   TIM10 CH1
 * RPWM PB9   TIM11 CH1
 * EN   PB12
 * ENC  TIM5
 */

/* ================= MOTOR OBJECTS ================= */

Motor_t motors[MOTOR_COUNT] =
{
    {
        .name = "M1_FRONT_LEFT",

        .lpwm_htim = &htim1,
        .lpwm_channel = TIM_CHANNEL_1,

        .rpwm_htim = &htim1,
        .rpwm_channel = TIM_CHANNEL_2,

        .en_port = GPIOC,
        .en_pin = GPIO_PIN_13,

        .encoder_htim = &htim2,

        .motor_sign = MOTOR_INVERT,
        .encoder_sign = ENCODER_NORMAL,

        .min_pwm_run = PWM_MIN_RUN_DEFAULT,

        .pid = {
            PID_KP, PID_KI, PID_KD,
            0, 0, 0
        }
    },

    {
        .name = "M2_FRONT_RIGHT",

        .lpwm_htim = &htim1,
        .lpwm_channel = TIM_CHANNEL_3,

        .rpwm_htim = &htim1,
        .rpwm_channel = TIM_CHANNEL_4,

        .en_port = GPIOC,
        .en_pin = GPIO_PIN_14,

        .encoder_htim = &htim3,

        .motor_sign = MOTOR_NORMAL,
        .encoder_sign = ENCODER_INVERT,

        .min_pwm_run = PWM_MIN_RUN_M2,

        .pid = {
            PID_KP, PID_KI, PID_KD,
            0, 0, 0
        }
    },

    {
        .name = "M3_REAR_LEFT",

        .lpwm_htim = &htim9,
        .lpwm_channel = TIM_CHANNEL_1,

        .rpwm_htim = &htim9,
        .rpwm_channel = TIM_CHANNEL_2,

        .en_port = GPIOC,
        .en_pin = GPIO_PIN_15,

        .encoder_htim = &htim4,

        .motor_sign = MOTOR_INVERT,
        .encoder_sign = ENCODER_NORMAL,

        .min_pwm_run = PWM_MIN_RUN_DEFAULT,

        .pid = {
            PID_KP, PID_KI, PID_KD,
            0, 0, 0
        }
    },

    {
        .name = "M4_REAR_RIGHT",

        .lpwm_htim = &htim10,
        .lpwm_channel = TIM_CHANNEL_1,

        .rpwm_htim = &htim11,
        .rpwm_channel = TIM_CHANNEL_1,

        .en_port = GPIOB,
        .en_pin = GPIO_PIN_12,

        .encoder_htim = &htim5,

        .motor_sign = MOTOR_NORMAL,
        .encoder_sign = ENCODER_INVERT,

        .min_pwm_run = PWM_MIN_RUN_DEFAULT,

        .pid = {
            PID_KP, PID_KI, PID_KD,
            0, 0, 0
        }
    }
};

/* ================= DEBUG ================= */

volatile int debug_pwm_m1 = 0;
volatile int debug_pwm_m2 = 0;
volatile int debug_pwm_m3 = 0;
volatile int debug_pwm_m4 = 0;

volatile float debug_speed_m1 = 0.0f;
volatile float debug_speed_m2 = 0.0f;
volatile float debug_speed_m3 = 0.0f;
volatile float debug_speed_m4 = 0.0f;

volatile float debug_target_m1 = 0.0f;
volatile float debug_target_m2 = 0.0f;
volatile float debug_target_m3 = 0.0f;
volatile float debug_target_m4 = 0.0f;

volatile int64_t debug_total_m1 = 0;
volatile int64_t debug_total_m2 = 0;
volatile int64_t debug_total_m3 = 0;
volatile int64_t debug_total_m4 = 0;

/* ================= ENCODER TIMING ================= */

static uint32_t encoder_last_tick = 0U;
static uint32_t control_dt_ms = CONTROL_PERIOD_MS;

volatile uint32_t debug_encoder_dt_ms = 0U;
volatile uint32_t debug_encoder_samples = 0U;
volatile uint32_t debug_encoder_late = 0U;
volatile uint32_t debug_encoder_max_dt_ms = 0U;

/* ================= FEEDFORWARD DEBUG ================= */

volatile float debug_ff_m1 = 0.0f;
volatile float debug_ff_m2 = 0.0f;
volatile float debug_ff_m3 = 0.0f;
volatile float debug_ff_m4 = 0.0f;

/* ================= PID DEBUG ================= */

volatile float debug_pid_m1 = 0.0f;
volatile float debug_pid_m2 = 0.0f;
volatile float debug_pid_m3 = 0.0f;
volatile float debug_pid_m4 = 0.0f;

/* ================= PWM COMMAND DEBUG ================= */

volatile float debug_pwm_command_m1 = 0.0f;
volatile float debug_pwm_command_m2 = 0.0f;
volatile float debug_pwm_command_m3 = 0.0f;
volatile float debug_pwm_command_m4 = 0.0f;

/* ================= PWM SATURATION DEBUG ================= */

volatile uint8_t debug_pwm_saturated[MOTOR_COUNT] =
{
    0U, 0U, 0U, 0U
};

volatile uint32_t debug_pwm_saturation_count[MOTOR_COUNT] =
{
    0U, 0U, 0U, 0U
};

/* ================= MOTOR ENABLE ================= */

void Motor_Enable(Motor_t *motor)
{
    HAL_GPIO_WritePin(
        motor->en_port,
        motor->en_pin,
        GPIO_PIN_SET
    );
}

void Motor_Disable(Motor_t *motor)
{
    HAL_GPIO_WritePin(
        motor->en_port,
        motor->en_pin,
        GPIO_PIN_RESET
    );
}

/* ================= PWM START ================= */

static void Motor_PWM_ChannelStart(
    TIM_HandleTypeDef *htim,
    uint32_t channel
)
{
    /*
     * TIM1 CH2N and CH3N
     * use complementary PWM outputs.
     */

    if (htim->Instance == TIM1 &&
        (channel == TIM_CHANNEL_2 ||
         channel == TIM_CHANNEL_3))
    {
        HAL_TIMEx_PWMN_Start(htim, channel);
    }
    else
    {
        HAL_TIM_PWM_Start(htim, channel);
    }
}

void Motor_PWM_Start(Motor_t *motor)
{
    Motor_PWM_ChannelStart(
        motor->lpwm_htim,
        motor->lpwm_channel
    );

    Motor_PWM_ChannelStart(
        motor->rpwm_htim,
        motor->rpwm_channel
    );

    Motor_Stop(motor);
}

/* ================= PWM OUTPUT ================= */

void Motor_SetPWM(Motor_t *motor, int pwm)
{
    uint32_t lpwm_max =
        __HAL_TIM_GET_AUTORELOAD(
            motor->lpwm_htim
        );

    uint32_t rpwm_max =
        __HAL_TIM_GET_AUTORELOAD(
            motor->rpwm_htim
        );

    uint32_t pwm_max = lpwm_max;

    if (rpwm_max < pwm_max)
    {
        pwm_max = rpwm_max;
    }

    if (pwm_max > PWM_MAX_VALUE)
    {
        pwm_max = PWM_MAX_VALUE;
    }

    /* Convert logical to physical direction */

    pwm *= motor->motor_sign;

    pwm = ClampInt(
        pwm,
        -(int)pwm_max,
        (int)pwm_max
    );

    if (pwm == 0)
    {
        Motor_Stop(motor);
        return;
    }

    Motor_Enable(motor);

    motor->current_pwm = pwm;

    if (pwm > 0)
    {
        __HAL_TIM_SET_COMPARE(
            motor->lpwm_htim,
            motor->lpwm_channel,
            (uint32_t)pwm
        );

        __HAL_TIM_SET_COMPARE(
            motor->rpwm_htim,
            motor->rpwm_channel,
            0U
        );
    }
    else
    {
        __HAL_TIM_SET_COMPARE(
            motor->lpwm_htim,
            motor->lpwm_channel,
            0U
        );

        __HAL_TIM_SET_COMPARE(
            motor->rpwm_htim,
            motor->rpwm_channel,
            (uint32_t)(-pwm)
        );
    }
}

/* ================= MOTOR STOP ================= */

void Motor_Stop(Motor_t *motor)
{
    __HAL_TIM_SET_COMPARE(
        motor->lpwm_htim,
        motor->lpwm_channel,
        0U
    );

    __HAL_TIM_SET_COMPARE(
        motor->rpwm_htim,
        motor->rpwm_channel,
        0U
    );

    motor->current_pwm = 0;

    Motor_Disable(motor);
}

void Motors_PWM_InitAll(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        Motor_PWM_Start(&motors[i]);
    }

    Motors_StopAll();
}

void Motors_StopAll(void)
{
    Motors_SetTargetSpeedAll(0.0f);

    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        motors[i].command_speed_mps = 0.0f;

        PID_Reset(&motors[i].pid);

        Motor_Stop(&motors[i]);

        debug_pwm_saturated[i] = 0U;
    }

    debug_ff_m1 = 0.0f;
    debug_ff_m2 = 0.0f;
    debug_ff_m3 = 0.0f;
    debug_ff_m4 = 0.0f;

    debug_pid_m1 = 0.0f;
    debug_pid_m2 = 0.0f;
    debug_pid_m3 = 0.0f;
    debug_pid_m4 = 0.0f;

    debug_pwm_command_m1 = 0.0f;
    debug_pwm_command_m2 = 0.0f;
    debug_pwm_command_m3 = 0.0f;
    debug_pwm_command_m4 = 0.0f;
}

/* ================= ENCODER RESET ================= */

void Encoder_Reset(Motor_t *motor)
{
    __HAL_TIM_SET_COUNTER(
        motor->encoder_htim,
        0U
    );

    motor->encoder_last_count = 0U;
    motor->encoder_delta = 0;
    motor->encoder_total_count = 0;

    motor->speed_raw_mps = 0.0f;
    motor->speed_mps = 0.0f;

    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
        if (motor == &motors[i])
        {
            EncoderSmooth_Reset(i);
            break;
        }
    }
}

/* ================= ENCODER INITIALIZATION ================= */

void Encoders_InitAll(void)
{
    EncoderSmooth_ResetAll();

    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        HAL_StatusTypeDef status =
            HAL_TIM_Encoder_Start(
                motors[i].encoder_htim,
                TIM_CHANNEL_ALL
            );

        if (status != HAL_OK)
        {
            Motors_StopAll();
            Error_Handler();
        }

        Encoder_Reset(&motors[i]);
    }

    encoder_last_tick = HAL_GetTick();
    control_dt_ms = CONTROL_PERIOD_MS;

    debug_encoder_dt_ms = 0U;
    debug_encoder_samples = 0U;
    debug_encoder_late = 0U;
    debug_encoder_max_dt_ms = 0U;

    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        debug_pwm_saturated[i] = 0U;
        debug_pwm_saturation_count[i] = 0U;
    }
}

/* ================= READ ENCODER DELTA ================= */

int32_t Encoder_ReadDelta(Motor_t *motor)
{
    uint32_t now_count =
        __HAL_TIM_GET_COUNTER(
            motor->encoder_htim
        );

    uint32_t arr =
        __HAL_TIM_GET_AUTORELOAD(
            motor->encoder_htim
        );

    uint64_t period =
        (uint64_t)arr + 1ULL;

    int64_t delta =
        (int64_t)now_count -
        (int64_t)motor->encoder_last_count;

    /* Handle timer wrap-around */

    if (delta > (int64_t)(period / 2ULL))
    {
        delta -= (int64_t)period;
    }
    else if (delta < -(int64_t)(period / 2ULL))
    {
        delta += (int64_t)period;
    }

    delta *= motor->encoder_sign;

    motor->encoder_last_count = now_count;
    motor->encoder_delta = (int32_t)delta;

    motor->encoder_total_count += delta;

    return motor->encoder_delta;
}

/* ================= SPEED CONVERSION ================= */

float Encoder_DeltaToMPS(int32_t delta)
{
    return ((float)delta * METER_PER_COUNT)
           / CONTROL_PERIOD_S;
}

/* ================= ENCODER SMOOTH V3.1 ================= */

void Encoders_UpdateAll(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
        Motor_t *m = &motors[i];

        int32_t delta =
            Encoder_ReadDelta(m);

        float filtered =
            EncoderSmooth_Update(
                i,
                delta,
                control_dt_ms
            );

        m->speed_raw_mps =
            encoder_smooth[i].raw_mps;

        m->speed_mps = filtered;
    }

    debug_encoder_dt_ms = control_dt_ms;

    debug_encoder_samples++;

    if (control_dt_ms > CONTROL_PERIOD_MS + 2U)
    {
        debug_encoder_late++;
    }

    if (control_dt_ms > debug_encoder_max_dt_ms)
    {
        debug_encoder_max_dt_ms = control_dt_ms;
    }
}

/* ================= SHARED ENCODER TIMER V3.2 ================= */

/*
 * One timing source shared by:
 *
 * 1. PID control
 * 2. Encoder-only watchdog mode
 *
 * This function is the only scheduled
 * caller of Encoders_UpdateAll().
 *
 * Returns actual elapsed time in ms.
 */

static uint32_t Motor_UpdateEncoderTimed(void)
{
    uint32_t now = HAL_GetTick();

    uint32_t dt_ms =
        now - encoder_last_tick;

    if (dt_ms < CONTROL_PERIOD_MS)
    {
        return 0U;
    }

    encoder_last_tick = now;
    control_dt_ms = dt_ms;

    Encoders_UpdateAll();

    return dt_ms;
}

/* ================= ENCODER ONLY ================= */

void Motors_EncoderUpdateOnly(void)
{
    /*
     * Called while UART watchdog is active.
     *
     * Motors were stopped by App_Task().
     * No PID or PWM command is generated.
     */

    (void)Motor_UpdateEncoderTimed();
}

/* ================= TARGET SPEED ================= */

void Motor_SetTargetSpeed(
    Motor_t *motor,
    float target_speed_mps
)
{
    target_speed_mps = ClampFloat(
        target_speed_mps,
        -TARGET_SPEED_LIMIT_MPS,
        TARGET_SPEED_LIMIT_MPS
    );

    /* Reset PID on direction reversal */

    if ((motor->target_speed_mps >
         TARGET_DEADBAND_MPS &&
         target_speed_mps <
         -TARGET_DEADBAND_MPS) ||

        (motor->target_speed_mps <
         -TARGET_DEADBAND_MPS &&
         target_speed_mps >
         TARGET_DEADBAND_MPS))
    {
        PID_Reset(&motor->pid);
    }

    motor->target_speed_mps =
        target_speed_mps;
}

void Motors_SetTargetSpeedAll(float speed_mps)
{
    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        Motor_SetTargetSpeed(
            &motors[i],
            speed_mps
        );
    }
}

void Motors_SetTargetSpeeds(
    float m1,
    float m2,
    float m3,
    float m4
)
{
    Motor_SetTargetSpeed(&motors[0], m1);
    Motor_SetTargetSpeed(&motors[1], m2);
    Motor_SetTargetSpeed(&motors[2], m3);
    Motor_SetTargetSpeed(&motors[3], m4);

    Motors_DebugUpdate();
}

/* ================= FEEDFORWARD V2 ================= */

static float Motor_CalculateFeedforward(
    uint8_t index,
    float command_mps
)
{
    float k = PWM_PER_MPS;
    float offset = 0.0f;

    switch (index)
    {
        case 0:
            k = PWM_FF_M1_K;
            offset = PWM_FF_M1_OFFSET;
            break;

        case 1:
            k = PWM_FF_M2_K;
            offset = PWM_FF_M2_OFFSET;
            break;

        case 2:
            k = PWM_FF_M3_K;
            offset = PWM_FF_M3_OFFSET;
            break;

        case 3:
            k = PWM_FF_M4_K;
            offset = PWM_FF_M4_OFFSET;
            break;

        default:
            return 0.0f;
    }

    if (command_mps > TARGET_DEADBAND_MPS)
    {
        return k * command_mps + offset;
    }

    if (command_mps < -TARGET_DEADBAND_MPS)
    {
        return k * command_mps - offset;
    }

    return 0.0f;
}

/* ================= PID + FF V2 CONTROL ================= */

void Motors_ControlUpdateAll(void)
{
    /*
     * Read encoder using the shared timer.
     * No separate control clock is used.
     */

    uint32_t dt_ms =
        Motor_UpdateEncoderTimed();

    if (dt_ms == 0U)
    {
        return;
    }

    float dt_s =
        (float)dt_ms * 0.001f;

    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        Motor_t *m = &motors[i];

        /* ================= RAMP ================= */

        float ramp_step =
            TARGET_ACCEL_LIMIT_MPS2 * dt_s;

        m->command_speed_mps = RampFloat(
            m->command_speed_mps,
            m->target_speed_mps,
            ramp_step
        );

        /* ================= STOP DEADBAND ================= */

        if (m->target_speed_mps <
                TARGET_DEADBAND_MPS &&
            m->target_speed_mps >
                -TARGET_DEADBAND_MPS &&
            m->command_speed_mps <
                TARGET_DEADBAND_MPS &&
            m->command_speed_mps >
                -TARGET_DEADBAND_MPS)
        {
            m->command_speed_mps = 0.0f;

            PID_Reset(&m->pid);
            Motor_Stop(m);

            debug_pwm_saturated[i] = 0U;

            switch (i)
            {
                case 0:
                    debug_ff_m1 = 0.0f;
                    debug_pid_m1 = 0.0f;
                    debug_pwm_command_m1 = 0.0f;
                    break;

                case 1:
                    debug_ff_m2 = 0.0f;
                    debug_pid_m2 = 0.0f;
                    debug_pwm_command_m2 = 0.0f;
                    break;

                case 2:
                    debug_ff_m3 = 0.0f;
                    debug_pid_m3 = 0.0f;
                    debug_pwm_command_m3 = 0.0f;
                    break;

                case 3:
                    debug_ff_m4 = 0.0f;
                    debug_pid_m4 = 0.0f;
                    debug_pwm_command_m4 = 0.0f;
                    break;
            }

            continue;
        }

        /* ================= PID ================= */

        float pid_output = PID_Update(
            &m->pid,
            m->command_speed_mps,
            m->speed_mps,
            dt_s
        );

        /* ================= FEEDFORWARD ================= */

        float ff_pwm = Motor_CalculateFeedforward(
            (uint8_t)i,
            m->command_speed_mps
        );

        

        /* ================= TOTAL PWM ================= */
#if WHEEL_PID_ENABLE
        /* FF + PI correction (gains and limits: robot_config.h). */
        float pid_output_pwm = pid_output;
#else
        /* V3-A: Feedforward-only diagnostic */
        float pid_output_pwm = 0.0f;
        (void)pid_output;
#endif
        float pwm_float = ff_pwm + pid_output_pwm;
        int pwm_cmd = (int)pwm_float;

        /* ================= MINIMUM PWM ================= */

        if (m->command_speed_mps >
            TARGET_DEADBAND_MPS)
        {
            if (pwm_cmd > 0 &&
                pwm_cmd < m->min_pwm_run)
            {
                pwm_cmd = m->min_pwm_run;
            }
        }
        else if (m->command_speed_mps <
                 -TARGET_DEADBAND_MPS)
        {
            if (pwm_cmd < 0 &&
                pwm_cmd > -m->min_pwm_run)
            {
                pwm_cmd = -m->min_pwm_run;
            }
        }

        /* ================= EFFECTIVE PWM LIMIT ================= */

        uint32_t lpwm_arr =
            __HAL_TIM_GET_AUTORELOAD(
                m->lpwm_htim
            );

        uint32_t rpwm_arr =
            __HAL_TIM_GET_AUTORELOAD(
                m->rpwm_htim
            );

        uint32_t effective_max =
            PWM_MAX_VALUE;

        if (lpwm_arr < effective_max)
        {
            effective_max = lpwm_arr;
        }

        if (rpwm_arr < effective_max)
        {
            effective_max = rpwm_arr;
        }

        /* ================= SATURATION DEBUG ================= */

        if (pwm_cmd > (int)effective_max ||
            pwm_cmd < -(int)effective_max)
        {
            debug_pwm_saturated[i] = 1U;

            debug_pwm_saturation_count[i]++;
        }
        else
        {
            debug_pwm_saturated[i] = 0U;
        }

        /* ================= PWM CLAMP ================= */

        pwm_cmd = ClampInt(
            pwm_cmd,
            -(int)effective_max,
            (int)effective_max
        );

        /* ================= DEBUG ================= */

        switch (i)
        {
            case 0:
                debug_ff_m1 = ff_pwm;
                debug_pid_m1 = pid_output;
                debug_pwm_command_m1 = (float)pwm_cmd;
                break;

            case 1:
                debug_ff_m2 = ff_pwm;
                debug_pid_m2 = pid_output;
                debug_pwm_command_m2 = (float)pwm_cmd;
                break;

            case 2:
                debug_ff_m3 = ff_pwm;
                debug_pid_m3 = pid_output;
                debug_pwm_command_m3 = (float)pwm_cmd;
                break;

            case 3:
                debug_ff_m4 = ff_pwm;
                debug_pid_m4 = pid_output;
                debug_pwm_command_m4 = (float)pwm_cmd;
                break;
        }

        /* ================= PWM OUTPUT ================= */

        Motor_SetPWM(m, pwm_cmd);
    }
}

/* ================= DEBUG UPDATE ================= */

void Motors_DebugUpdate(void)
{
    debug_pwm_m1 = motors[0].current_pwm;
    debug_pwm_m2 = motors[1].current_pwm;
    debug_pwm_m3 = motors[2].current_pwm;
    debug_pwm_m4 = motors[3].current_pwm;

    debug_speed_m1 = motors[0].speed_mps;
    debug_speed_m2 = motors[1].speed_mps;
    debug_speed_m3 = motors[2].speed_mps;
    debug_speed_m4 = motors[3].speed_mps;

    debug_target_m1 = motors[0].target_speed_mps;
    debug_target_m2 = motors[1].target_speed_mps;
    debug_target_m3 = motors[2].target_speed_mps;
    debug_target_m4 = motors[3].target_speed_mps;

    debug_total_m1 = motors[0].encoder_total_count;
    debug_total_m2 = motors[1].encoder_total_count;
    debug_total_m3 = motors[2].encoder_total_count;
    debug_total_m4 = motors[3].encoder_total_count;
}
