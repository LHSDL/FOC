/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "foc.h"
#include "as5600.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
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
static uint8_t  rx_byte;
static char     rx_buf[32];
static volatile uint8_t rx_idx   = 0;
static volatile uint8_t rx_ready = 0;
static volatile uint8_t control_tick_1khz = 0;
static volatile uint8_t fault_report_pending = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  static uint8_t control_divider = 0;

  if (htim->Instance != TIM2)
    return;

  if (control_mode == MODE_SPEED)
    velocityOpenloop(current_speed);

  if (++control_divider >= CONTROL_TASK_DIVIDER)
  {
    control_divider = 0;
    control_tick_1khz = 1;
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == MOTOR_FLT_Pin)
  {
    motorFaultTrip();
    fault_report_pending = 1;
  }
}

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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

  uint8_t mag_ok = AS5600_Init();

  HAL_TIM_Base_Start_IT(&htim2);

  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);

  HAL_UART_Transmit(&huart3, (uint8_t *)"FOC Ready\r\n", strlen("FOC Ready\r\n"), 100);

  if(!mag_ok)
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)"AS5600 OK\r\n", 12, 100);
  }
  else
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)"AS5600 FAIL\r\n", 14, 100);
  }

  float ramped_position = 0.0f;
  uint32_t position_ramp_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (fault_report_pending)
    {
      fault_report_pending = 0;
      HAL_UART_Transmit(&huart3, (uint8_t *)"FAULT: MOTOR DISABLED\r\n", 23, 100);
    }

    if (control_tick_1khz)
    {
      control_tick_1khz = 0;

    if (motor_enabled &&
        HAL_GPIO_ReadPin(MOTOR_FLT_GPIO_Port, MOTOR_FLT_Pin) == GPIO_PIN_RESET)
    {
      motorFaultTrip();
      fault_report_pending = 1;
    }

    /* 读 AS5600 角度 (供位置控制用) */
    {
      uint16_t raw = AS5600_ReadRawAngle();
      if (raw != 0xFFFF)
        motorUpdateSensor(raw);
    }

    /* 位置模式：主循环 1kHz 控制（和 AS5600 更新同步）*/
    if (control_mode == MODE_POSITION && motor_enabled)
    {
      uint32_t now = HAL_GetTick();
      float dt_s = (float)(now - position_ramp_tick) * 0.001f;
      position_ramp_tick = now;

      ramped_position = positionRamp(ramped_position, target_position, dt_s);
      positionControl(ramped_position);
    }

    if (control_mode == MODE_TORQUE && motor_enabled)
    {
      float mech_rad = current_position * (3.14159265f / 180.0f);
      float angle_el = normalizeAngle(-mech_rad * (float)MOTOR_POLE_PAIRS - zero_electric_angle);
      setPhaseVoltage(debug_torque, 0.0f, angle_el);
    }

    if (control_mode == MODE_VELOCITY && motor_enabled)
    {
      updateVelocityRamp(constrainVelocityTarget(target_velocity));
      velocityControl(current_velocity_target);
    }

    /* 速度斜坡 (仅速度模式需要) */
    if (control_mode == MODE_SPEED)
      updateSpeedRamp(target_speed);

    }

    if (rx_ready)
    {
      rx_ready = 0;

      if (strncmp(rx_buf, "speed", 5) == 0)
      {
        control_mode = MODE_SPEED;
        target_speed = (float)atof(rx_buf + 5);
        char buf[32];
        int n = sprintf(buf, "OK SPD %d\r\n", (int)target_speed);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else if (strncmp(rx_buf, "vel", 3) == 0)
      {
        if (control_mode != MODE_VELOCITY)
        {
          current_velocity_target = measured_velocity;
          resetVelocityController();
        }

        control_mode = MODE_VELOCITY;
        target_velocity = (float)atof(rx_buf + 3);
        target_velocity = _constrain(target_velocity, -VELOCITY_TARGET_MAX,
                                     VELOCITY_TARGET_MAX);
        char buf[32];
        int n = sprintf(buf, "OK VEL %d\r\n", (int)target_velocity);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else if (strncmp(rx_buf, "pos", 3) == 0)
      {
        if (control_mode != MODE_POSITION)
          ramped_position = current_position;

        control_mode = MODE_POSITION;
        target_position = (float)atof(rx_buf + 3);
        target_position = fmodf(target_position, 360.0f);
        if (target_position < 0.0f) target_position += 360.0f;
        target_position = constrainPositionTarget(target_position);
        position_ramp_tick = HAL_GetTick();
        char buf[32];
        int n = sprintf(buf, "OK POS %d\r\n", (int)target_position);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else if (strncmp(rx_buf, "torque", 6) == 0)
      {
        control_mode = MODE_TORQUE;
        debug_torque = (float)atof(rx_buf + 6);
        debug_torque = _constrain(debug_torque, -PID_OUTPUT_MAX, PID_OUTPUT_MAX);
        char buf[32];
        int n = sprintf(buf, "OK TORQUE %d\r\n", (int)debug_torque);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else if (strcmp(rx_buf, "align") == 0)
      {
        char buf[64];

        if (!motor_enabled)
        {
          HAL_UART_Transmit(&huart3, (uint8_t *)"ERR start first\r\n", 17, 100);
        }
        else
        {
          control_mode = MODE_TORQUE;
          debug_torque = 0.0f;

          HAL_UART_Transmit(&huart3, (uint8_t *)"ALIGN...\r\n", 10, 100);

          setPhaseVoltage(0.0f, ALIGN_VOLTAGE, 0.0f);
          HAL_Delay(1000);

          uint16_t raw = AS5600_ReadRawAngle();
          if (raw == 0xFFFF)
          {
            setPhaseVoltage(0.0f, 0.0f, 0.0f);
            HAL_UART_Transmit(&huart3, (uint8_t *)"ALIGN FAIL\r\n", 12, 100);
          }
          else
          {
            current_position = (float)raw * 360.0f / 4096.0f;
            float mech_rad = current_position * (3.14159265f / 180.0f);
            zero_electric_angle = normalizeAngle(-mech_rad * (float)MOTOR_POLE_PAIRS);
            setPhaseVoltage(0.0f, 0.0f, 0.0f);

            int n = sprintf(buf, "ALIGN OK raw=%u pos=%d zero=%d\r\n",
              raw, (int)current_position, (int)(zero_electric_angle * 1000.0f));
            HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
          }
        }
      }
      else if (strcmp(rx_buf, "stop") == 0)
      {
        motor_enabled = 0;
        target_speed = 0.0f;
        current_speed = 0.0f;
        target_velocity = 0.0f;
        current_velocity_target = 0.0f;
        resetVelocityController();
        HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
        HAL_UART_Transmit(&huart3, (uint8_t *)"STOP\r\n", 5, 100);
      }
      else if (strcmp(rx_buf, "start") == 0)
      {
        if (motor_fault_latched ||
            HAL_GPIO_ReadPin(MOTOR_FLT_GPIO_Port, MOTOR_FLT_Pin) == GPIO_PIN_RESET)
        {
          motorFaultTrip();
          HAL_UART_Transmit(&huart3, (uint8_t *)"ERR FAULT: clearfault first\r\n", 29, 100);
        }
        else
        {
          motor_enabled = 1;
          if (control_mode == MODE_POSITION)
          {
            ramped_position = current_position;
            position_ramp_tick = HAL_GetTick();
          }
          else if (control_mode == MODE_VELOCITY)
          {
            current_velocity_target = measured_velocity;
            resetVelocityController();
          }
          HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
          HAL_UART_Transmit(&huart3, (uint8_t *)"START\r\n", 6, 100);
        }
      }
      else if (strcmp(rx_buf, "clearfault") == 0)
      {
        if (HAL_GPIO_ReadPin(MOTOR_FLT_GPIO_Port, MOTOR_FLT_Pin) == GPIO_PIN_RESET)
        {
          HAL_UART_Transmit(&huart3, (uint8_t *)"ERR FLT LOW\r\n", 13, 100);
        }
        else
        {
          motor_fault_latched = 0;
          HAL_UART_Transmit(&huart3, (uint8_t *)"FAULT CLEARED\r\n", 15, 100);
        }
      }
      else if (strcmp(rx_buf, "status") == 0)
      {
        char buf[80];
        uint8_t flt_low = (HAL_GPIO_ReadPin(MOTOR_FLT_GPIO_Port, MOTOR_FLT_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
        int8_t limit_state = softLimitState();
        if (control_mode == MODE_POSITION) {
          float err = constrainPositionTarget(ramped_position) - current_position;
          if (!SOFT_LIMIT_ENABLED) {
            if (err > 180.0f) err -= 360.0f;
            if (err < -180.0f) err += 360.0f;
          }
          float uq = PID_KP * err;
          uq = _constrain(uq, -PID_OUTPUT_MAX, PID_OUTPUT_MAX);
          int n = sprintf(buf, "POS tg=%d rp=%d cur=%d vel=%d err=%d up=%d en=%d flt=%u lat=%u lim=%d\r\n",
            (int)target_position, (int)ramped_position, (int)current_position,
            (int)measured_velocity, (int)err, (int)uq, motor_enabled, flt_low,
            motor_fault_latched, (int)limit_state);
          HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
        } else if (control_mode == MODE_VELOCITY) {
          int n = sprintf(buf, "VEL tg=%d cmd=%d cur=%d uq10=%d en=%d flt=%u lat=%u lim=%d\r\n",
            (int)target_velocity, (int)current_velocity_target,
            (int)measured_velocity, (int)(velocity_uq * 10.0f), motor_enabled,
            flt_low, motor_fault_latched, (int)limit_state);
          HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
        } else if (control_mode == MODE_TORQUE) {
          int n = sprintf(buf, "TORQUE uq=%d cur=%d vel=%d en=%d flt=%u lat=%u lim=%d\r\n",
            (int)debug_torque, (int)current_position, (int)measured_velocity,
            motor_enabled, flt_low, motor_fault_latched, (int)limit_state);
          HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
        } else {
          int n = sprintf(buf, "SPD spd=%d tg=%d vel=%d en=%d flt=%u lat=%u lim=%d\r\n",
            (int)current_speed, (int)target_speed, (int)measured_velocity,
            motor_enabled, flt_low, motor_fault_latched, (int)limit_state);
          HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
        }
      }
      else if(strcmp(rx_buf, "angle") == 0)
      {
        uint16_t raw = AS5600_ReadRawAngle();
        uint16_t mag = AS5600_ReadMagnitude();
        uint8_t status = AS5600_ReadStatus();
        /* microlib 不支持 %f，用整数算度数 */
        uint16_t deg      = (uint16_t)((uint32_t)raw * 360U / 4096U);
        uint16_t deg_frac = (uint16_t)(((uint32_t)raw * 3600U / 4096U) % 10U);
        char buf[64];
        int n = sprintf(buf, "raw=%u mag=%u st=0x%02X md=%u ml=%u mh=%u angle=%u.%u\r\n",
          raw, mag, status,
          (status & AS5600_STATUS_MD) ? 1U : 0U,
          (status & AS5600_STATUS_ML) ? 1U : 0U,
          (status & AS5600_STATUS_MH) ? 1U : 0U,
          deg, deg_frac);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else if(strcmp(rx_buf, "phase") == 0)
      {
        /* 显示当前相位偏移 */
        char buf[32];
        int n = sprintf(buf, "phase=%d\r\n", (int)(phase_offset * 100.0f));
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else if(strncmp(rx_buf, "phase", 5) == 0)
      {
        /* phase -50 → 设偏移 -0.50 rad (百分之一度为单位) */
        phase_offset = (float)atof(rx_buf + 5) / 100.0f;
        char buf[32];
        int n = sprintf(buf, "OK phase=%d\r\n", (int)(phase_offset * 100.0f));
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
      else
      {
        char buf[64];
        int n = sprintf(buf, "UNKNOWN:%s\r\n", rx_buf);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, n, 100);
      }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    uint8_t ch = rx_byte;
    if (ch == '\r' || ch == '\n')
    {
      if (rx_idx > 0)
      {
        rx_buf[rx_idx] = '\0';
        rx_ready = 1;
        rx_idx   = 0;
      }
    }
    else if (rx_idx < 31 && ch >= ' ' && ch <= '~')
    {
      rx_buf[rx_idx++] = (char)ch;
    }
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
