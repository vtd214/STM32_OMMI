
#include "app.h"

#include "main.h"
#include "motor.h"
#include "rs485_protocol.h"
#include "robot_config.h"
#include "imu_bmi088.h"

#include <stdint.h>

/* ================= VARIABLES ================= */

static uint32_t last_feedback_time = 0U;

static uint8_t watchdog_active = 1U;

/* ================= WATCHDOG DEBUG ================= */

volatile uint32_t debug_watchdog_timeout_count = 0U;
volatile uint32_t debug_watchdog_last_age_ms = 0U;
volatile uint32_t debug_watchdog_last_trip_ms = 0U;

/* ================= ENCODER DEBUG ================= */

volatile uint32_t debug_app_encoder_samples = 0U;

#if BMI088_ENABLE
static uint32_t last_imu_time = 0U;
#endif

/* ================= INITIALIZATION ================= */

void App_Init(void)
{
    /* ================= PWM INITIALIZATION ================= */

    Motors_PWM_InitAll();

    /* ================= ENCODER INITIALIZATION ================= */

    Encoders_InitAll();

    /* ================= PID INITIALIZATION ================= */

    for (int i = 0; i < MOTOR_COUNT; i++)
    {
        PID_Reset(&motors[i].pid);

        motors[i].target_speed_mps = 0.0f;

        motors[i].command_speed_mps = 0.0f;
    }

    /* ================= UART INITIALIZATION ================= */

    RS485_Init();

    /* ================= OPTIONAL IMU ================= */

#if BMI088_ENABLE
    BMI088_Init();
#endif

    /* ================= SAFE INITIAL STATE ================= */

    Motors_StopAll();

    Motors_DebugUpdate();

    watchdog_active = 1U;

    debug_uart_watchdog = 1U;

    debug_watchdog_timeout_count = 0U;

    debug_watchdog_last_age_ms = 0U;

    debug_watchdog_last_trip_ms = 0U;

    debug_app_encoder_samples = 0U;

    last_feedback_time = HAL_GetTick();

#if BMI088_ENABLE
    last_imu_time = last_feedback_time;
#endif
}

/* ================= APPLICATION TASK ================= */

void App_Task(void)
{
    /* ================= UART PROCESSING ================= */

    /*
     * Process received bytes and valid frames.
     */

    RS485_Process();

    uint32_t now = HAL_GetTick();

    /* ================= WATCHDOG CHECK ================= */

    uint8_t has_velocity =
        RS485_HasVelocityCommand();

    uint32_t command_age_ms =
        now - RS485_GetLastCommandTime();

    uint8_t expired =
        (!has_velocity ||
         command_age_ms > UART_WATCHDOG_TIMEOUT_MS);

    debug_watchdog_last_age_ms =
        command_age_ms;

    if (expired)
    {
        /*
         * Transition:
         *
         * NORMAL -> WATCHDOG
         *
         * Stop PWM and clear targets.
         */

        if (!watchdog_active)
        {
            Motors_StopAll();

            debug_watchdog_timeout_count++;

            debug_watchdog_last_trip_ms = now;
        }

        watchdog_active = 1U;

        debug_uart_watchdog = 1U;
    }
    else
    {
        /*
         * A recent valid velocity frame
         * is available.
         */

        watchdog_active = 0U;

        debug_uart_watchdog = 0U;
    }

    /* ================= ENCODER + MOTOR CONTROL ================= */

    uint32_t samples_before =
        debug_encoder_samples;

    if (watchdog_active)
    {
        /*
         * WATCHDOG ACTIVE:
         *
         * Motors are already stopped.
         *
         * Use the same encoder timer,
         * but do not run PID.
         */

        Motors_EncoderUpdateOnly();
    }
    else
    {
        /*
         * NORMAL MODE:
         *
         * Shared Encoder Timing V3.2
         * Encoder Smooth V3.1
         * PID + Feedforward V2
         * PWM saturation monitor
         */

        Motors_ControlUpdateAll();
    }

    /* ================= UPDATE DEBUG ================= */

    if (debug_encoder_samples != samples_before)
    {
        Motors_DebugUpdate();

        debug_app_encoder_samples =
            debug_encoder_samples;
    }

    /* ================= OPTIONAL IMU ================= */

#if BMI088_ENABLE
    if ((uint32_t)(now - last_imu_time) >=
        CONTROL_PERIOD_MS)
    {
        last_imu_time = now;

        BMI088_Task();
    }
#endif

    /* ================= UART FEEDBACK ================= */

    if ((uint32_t)(now - last_feedback_time) >=
        UART_FEEDBACK_PERIOD_MS)
    {
        last_feedback_time = now;

        /*
         * Continue sending wheel telemetry
         * while watchdog is active.
         */

        RS485_SendFeedback();
        RS485_SendImuFeedback();
    }
}
