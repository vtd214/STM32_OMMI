
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ================= MOTOR ================= */

#define MOTOR_COUNT                   4

#define MOTOR_NORMAL                  1
#define MOTOR_INVERT                 -1

#define ENCODER_NORMAL                1
#define ENCODER_INVERT               -1

/* ================= PWM ================= */

#define PWM_MAX_VALUE               999
#define PWM_MIN_RUN_DEFAULT          60
#define PWM_MIN_RUN_M2               60

/* Original feedforward - fallback */
#define PWM_PER_MPS               330.0f

/*
 * FEEDFORWARD V2
 *
 * M1: Experimentally calibrated.
 * M2-M4: Provisional values based on M1.
 *
 * 2026-12-19: all four K/offset refitted on the HSE clock (feature/hse-clock-16mhz)
 * from a hung-wheel FF-only sweep 0.1-0.4 m/s (motor_sweep_hse_20261219_015546):
 * PWM = K*v + offset fitted against measured speed. Old values: M1 1526/24.3,
 * M2 1515/21.3, M3 1585/18.1, M4 1535/20.6.
 *
 * PWM approximately = K * speed + offset
 *
 * Current configuration:
 * M1 = -1 motor sign
 * M2 = +1 motor sign
 * M3 = -1 motor sign
 * M4 = +1 motor sign
 */

#define PWM_FF_M1_K              1543.9f
#define PWM_FF_M1_OFFSET           23.0f

#define PWM_FF_M2_K              1571.1f
#define PWM_FF_M2_OFFSET           20.8f

#define PWM_FF_M3_K              1548.1f
#define PWM_FF_M3_OFFSET           15.8f

#define PWM_FF_M4_K              1595.2f
#define PWM_FF_M4_OFFSET           17.1f

/* ================= CONTROL ================= */

#define CONTROL_PERIOD_MS            10U
#define CONTROL_PERIOD_S          0.010f

/* Acceleration ramp */
#define TARGET_ACCEL_LIMIT_MPS2    0.4f

#define TARGET_RAMP_STEP_MPS \
    (TARGET_ACCEL_LIMIT_MPS2 * CONTROL_PERIOD_S)

#define TARGET_DEADBAND_MPS        0.02f
#define TARGET_SPEED_LIMIT_MPS      2.0f

/* Legacy filter parameter */
#define SPEED_FILTER_ALPHA         0.30f

/* ================= ENCODER ================= */

#define PI_VALUE              3.14159265358979323846f

/* Experimentally used wheel diameter */
#define WHEEL_DIAMETER_M          0.097f

#define WHEEL_CIRCUMFERENCE_M \
    (PI_VALUE * WHEEL_DIAMETER_M)

/*
 * Nominal motor/encoder parameters.
 *
 * Retained for documentation and
 * compatibility with other modules.
 *
 * Do not use ENCODER_COUNT_NOMINAL
 * to replace the calibrated CPR.
 */

#define ENCODER_PPR               110.0f
#define GEAR_RATIO                 56.0f
#define ENCODER_MULTIPLIER          4.0f

#define ENCODER_COUNT_NOMINAL \
    (ENCODER_PPR * GEAR_RATIO * ENCODER_MULTIPLIER)

/*
 * Encoder calibration:
 *
 * Motor 4, 10 wheel revolutions:
 * Test 1 = 35938 counts
 * Test 2 = 36034 counts
 *
 * Average:
 * (35938 + 36034) / 20
 * = 3598.6 counts/wheel revolution
 */

#define ENCODER_COUNT_PER_REV     3598.6f

#define METER_PER_COUNT \
    (WHEEL_CIRCUMFERENCE_M / ENCODER_COUNT_PER_REV)

/* ================= MECANUM ================= */

/*
 * Kinematic geometry:
 * Half wheelbase dimensions in meters.
 *
 * Measured 2026-12-19: wheelbase 0.34011 m, track 0.33569 m
 * -> a = 0.170055 m, b = 0.167845 m (was 0.20/0.20). Must match base_x/base_y
 * of pi_amr_controller on the Pi.
 */

#define MECANUM_BASE_X_M          0.170055f
#define MECANUM_BASE_Y_M          0.167845f

/* ================= PID ================= */

/*
 * Current tested PID configuration.
 *
 * Important:
 * PID output is a PWM correction.
 * Feedforward supplies most of the PWM.
 */

#define PID_KP                    1.0f
#define PID_KI                    1.0f
#define PID_KD                    0.05f

#define PID_INTEGRAL_LIMIT         2.0f
#define PID_OUTPUT_LIMIT         250.0f

/* ================= UART PROTOCOL ================= */

#define UART_HEADER_1             0xAAU
#define UART_HEADER_2             0x55U

#define UART_CMD_VELOCITY         0x01U
#define UART_CMD_PID              0x02U

#define UART_FEEDBACK_VELOCITY    0x01U
#define UART_FEEDBACK_PID         0x03U

/* PC -> STM32 */
#define UART_FRAME_VELOCITY_SIZE   10U
#define UART_FRAME_PID_SIZE        28U

/* STM32 -> PC */
#define UART_FEEDBACK_VELOCITY_SIZE 12U
#define UART_FEEDBACK_PID_SIZE      10U

#define UART_RX_RING_SIZE         128U

#define UART_TX_TIMEOUT_MS          5U

/* Wheel telemetry ~50 Hz */
#define UART_FEEDBACK_PERIOD_MS    20U

// imu
#define UART_FEEDBACK_IMU       0x04U
#define UART_FEEDBACK_IMU_SIZE   10U
/* ================= WATCHDOG ================= */

/*
 * Stop motors when no valid velocity
 * command has been received for >500 ms.
 *
 * Requires the Watchdog V2 implementation
 * in app.c.
 */

#define UART_WATCHDOG_TIMEOUT_MS  500U

/* ================= IMU ================= */

/* BMI088 disabled in current build */
#define BMI088_ENABLE               0

#endif /* ROBOT_CONFIG_H */
