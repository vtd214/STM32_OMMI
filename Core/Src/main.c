/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    : main.c
 * @brief   : STM32F401CCU6 - Mecanum Robot Controller
 *
 * PROJECT: ros2_ommi
 *
 * FIRMWARE:
 * - Encoder Smooth V3.1
 * - Encoder Timing V3.2
 * - PID + Feedforward V2
 * - UART Watchdog V2
 * - PWM Saturation Monitoring
 *
 * HARDWARE:
 * - 4 DC motors with BTS7960
 * - 4 quadrature encoders
 * - USART1 communication
 * - Raspberry Pi / ROS 2 controller
 *
 * CONTROL PIPELINE:
 *
 * ROS2 /cmd_vel
 *       |
 * Raspberry Pi
 *       |
 * USART1
 *       |
 * RS485_Process()
 *       |
 * Mecanum inverse kinematics
 *       |
 * Motor target velocity
 *       |
 * Encoder Smooth + PID + FF
 *       |
 * PWM -> BTS7960 -> 4 motors
 *       |
 * Encoder feedback
 *       |
 * RS485_SendFeedback()
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "app.h"
#include "motor.h"
#include "robot_config.h"

/* BMI088 - ADDED */
#include "bmi088.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* BMI088 - ADDED */
BMI088_ID_Result_t imu_test;
volatile uint8_t imu_id_ok = 0;

/* New: BMI088 raw-data test */
BMI088_RawData_t imu_data;
volatile uint8_t imu_data_ok = 0;
/*
 * Clock source actually in use, readable over SWD (see SystemClock_Config):
 * 0x48534531 'HSE1' = HSE 25 MHz -> PLL 32 MHz -> AHB/2 = 16 MHz
 * 0x48534930 'HSI0' = fallback to the original HSI 16 MHz configuration
 */
volatile uint32_t tiv_clock_source = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */

  /*
   * Initialize application:
   *
   * 1. Motor PWM
   * 2. Quadrature encoders
   * 3. Encoder Smooth V3.1
   * 4. PID + Feedforward V2
   * 5. UART communication
   * 6. Watchdog V2
   */

  App_Init();

  /*
   * Explicit safe startup state.
   *
   * PWM outputs = 0.
   * Targets = 0.
   */

  Motors_StopAll();

  /*
   * ========================================
   * BMI088 - ADDED
   * ========================================
   *
   * Check accelerometer and gyroscope IDs
   * once during startup.
   *
   * This test does not modify motor PID,
   * encoder, PWM or UART configurations.
   */



  /* BMI088 hardware test */

  imu_test = BMI088_CheckID();

  imu_id_ok =
      (imu_test.acc_status == HAL_OK &&
       imu_test.gyro_status == HAL_OK &&
       imu_test.acc_id == BMI088_ACC_CHIP_ID &&
       imu_test.gyro_id == BMI088_GYRO_CHIP_ID);

  imu_data_ok = 0;

  if (imu_id_ok)
  {
      if (BMI088_HW_Init() == HAL_OK)
      {
          HAL_Delay(20);

          if (BMI088_ReadData(&imu_data) == HAL_OK)
          {
              imu_data_ok = 1;

              /* Start 3000-sample diagnostic */
              BMI088_DiagStart();
          }
      }
  }



  /* END BMI088 - ADDED */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /*
     * NORMAL OPERATION:
     *
     * - Process UART commands.
     * - Evaluate UART watchdog.
     * - Update encoders every ~10 ms.
     * - Run PID + FF when allowed.
     * - Keep PWM stopped on timeout.
     * - Send velocity feedback ~50 Hz.
     */

    App_Task();
    BMI088_HW_Task();
  }

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /*
   * Clock fix (feature/hse-clock-16mhz).
   * On HSI with default trim the HAL tick measured 0.97832 ms per real ms
   * (vs NTP-synced Pi clock over 122 s), i.e. the MCU ran ~2.2 % slow, which
   * also skewed yaw integration, encoder speeds, the 10 ms loop and UART baud.
   * Now: HSE 25 MHz -> PLL (M=25, N=192, P=6) = 32 MHz SYSCLK -> AHB/2.
   * HCLK, PCLK1 and PCLK2 stay exactly 16 MHz as before, so timer/PWM/UART
   * prescalers and SystemCoreClock-based settings are unchanged.
   * If HSE does not start, fall back to the original HSI configuration
   * instead of Error_Handler; tiv_clock_source records which path ran.
   */

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /* ---- Preferred path: HSE 25 MHz -> PLL 32 MHz -> HCLK 16 MHz ---- */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;   /* VCO in  = 1 MHz   */
  RCC_OscInitStruct.PLL.PLLN = 192;  /* VCO out = 192 MHz */
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV6; /* SYSCLK = 32 MHz */
  RCC_OscInitStruct.PLL.PLLQ = 4;    /* 48 MHz */

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) == HAL_OK)
  {
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;  /* HCLK 16 MHz */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;   /* 16 MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;   /* 16 MHz */

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) == HAL_OK)
    {
      tiv_clock_source = 0x48534531U; /* 'HSE1' */
      return;
    }
  }

  /* ---- Fallback: original HSI 16 MHz configuration ---- */
  RCC_OscInitStruct = (RCC_OscInitTypeDef){0};
  RCC_ClkInitStruct = (RCC_ClkInitTypeDef){0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  tiv_clock_source = 0x48534930U; /* 'HSI0' */
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  /*
   * Attempt to stop PWM if an error
   * occurs after motor initialization.
   *
   * Independent motor power cutoff
   * is still required.
   */

  Motors_StopAll();

  __disable_irq();

  while (1)
  {
  }

  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  (void)file;
  (void)line;

  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
