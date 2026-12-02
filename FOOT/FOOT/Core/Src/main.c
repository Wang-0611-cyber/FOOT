/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "stm32f0xx_hal_adc_ex.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_VREF_MV 3300U    /* ADC reference voltage in mV */
#define ADC_MAX_VALUE 4095U  /* 12-bit ADC full-scale value */
#define ADC_CHANNEL_COUNT 8U
#define SENSOR_CAL_POINTS 42U
#define ADC_SAMPLE_PERIOD_MS 10U
#define GAIT_ACTIVE_ON_CENTI_KG 40U
#define GAIT_ACTIVE_OFF_CENTI_KG 25U
#define GAIT_DEBOUNCE_FRAMES 3U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static char uart_tx_buffer[192];
static volatile uint16_t adc_dma_values[ADC_CHANNEL_COUNT];
static volatile uint8_t adc_frame_ready;
static volatile uint8_t adc_frame_error;
static uint8_t adc_frame_busy;
typedef enum
{
  GAIT_STATE_FOREFOOT_LIFT = 1U,
  GAIT_STATE_SUSPENDED = 2U,
  GAIT_STATE_HEEL_STRIKE = 3U,
  GAIT_STATE_FULL_CONTACT = 4U
} GaitState;

static GaitState gait_state = GAIT_STATE_SUSPENDED;
static GaitState gait_pending_state = GAIT_STATE_SUSPENDED;
static uint8_t gait_pending_frames;
static uint8_t gait_cycle_armed;
static uint32_t gait_step_count;
static uint8_t gait_point_active[ADC_CHANNEL_COUNT];
/*
 * 4.7 kOhm ZNX-01 curve, using the graph nodes plus the measured
 * 0.40 kg / 30 kOhm and 10 kg / 2.5 kOhm divider points.
 * Intermediate entries are piecewise-linear estimates, not measurements.
 */
static const uint16_t sensor_load_centi_kg[SENSOR_CAL_POINTS] = {
  0U, 25U, 40U, 50U, 75U, 100U, 125U, 150U, 175U, 200U,
  225U, 250U, 275U, 300U, 325U, 350U, 375U, 400U, 425U, 450U,
  475U, 500U, 525U, 550U, 575U, 600U, 625U, 650U, 675U, 700U,
  725U, 750U, 775U, 800U, 825U, 850U, 875U, 900U, 925U, 950U,
  975U, 1000U
};
#define SENSOR_47K_CURVE_MV { \
  3300U, 3021U, 2853U, 2773U, 2572U, 2371U, 2170U, 1969U, 1769U, 1650U, \
  1625U, 1600U, 1575U, 1550U, 1525U, 1500U, 1475U, 1450U, 1431U, 1413U, \
  1394U, 1375U, 1356U, 1338U, 1319U, 1300U, 1290U, 1280U, 1270U, 1260U, \
  1250U, 1240U, 1230U, 1220U, 1211U, 1202U, 1192U, 1183U, 1174U, 1165U, \
  1155U, 1146U }
static const uint16_t sensor_voltage_table_mv[ADC_CHANNEL_COUNT][SENSOR_CAL_POINTS] = {
  SENSOR_47K_CURVE_MV, SENSOR_47K_CURVE_MV,
  SENSOR_47K_CURVE_MV, SENSOR_47K_CURVE_MV,
  SENSOR_47K_CURVE_MV, SENSOR_47K_CURVE_MV,
  SENSOR_47K_CURVE_MV, SENSOR_47K_CURVE_MV
};
#undef SENSOR_47K_CURVE_MV

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc_handle)
{
  if (adc_handle->Instance == ADC1)
  {
    adc_frame_ready = 1U;
  }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc_handle)
{
  if (adc_handle->Instance == ADC1)
  {
    adc_frame_error = 1U;
  }
}

static uint16_t SensorVoltageToCentiKg(uint32_t voltage_mv,
                                       const uint16_t *voltage_table_mv)
{
  uint8_t index;

  if (voltage_mv >= voltage_table_mv[0])
  {
    return 0U;
  }
  if (voltage_mv <= voltage_table_mv[SENSOR_CAL_POINTS - 1U])
  {
    return sensor_load_centi_kg[SENSOR_CAL_POINTS - 1U];
  }

  for (index = 0U; index < (SENSOR_CAL_POINTS - 1U); index++)
  {
    uint32_t upper_mv = voltage_table_mv[index];
    uint32_t lower_mv = voltage_table_mv[index + 1U];

    if ((voltage_mv <= upper_mv) && (voltage_mv >= lower_mv))
    {
      return (uint16_t)(sensor_load_centi_kg[index]
             + ((upper_mv - voltage_mv)
             * (sensor_load_centi_kg[index + 1U] - sensor_load_centi_kg[index])
             + ((upper_mv - lower_mv) / 2U)) / (upper_mv - lower_mv));
    }
  }

  return 0U;
}

static uint8_t GaitStateUpdate(const uint16_t *weight_centi_kg)
{
  uint8_t channel;
  uint8_t forefoot_count = 0U;
  uint8_t lateral_count = 0U;
  uint8_t heel_count = 0U;
  uint8_t active_count = 0U;
  uint8_t forefoot_active;
  uint8_t lateral_active;
  uint8_t heel_active;
  uint8_t full_contact;
  uint8_t any_active;
  GaitState candidate = gait_state;
  GaitState previous_state = gait_state;
  uint8_t state_changed = 0U;

  for (channel = 0U; channel < ADC_CHANNEL_COUNT; channel++)
  {
    if (gait_point_active[channel] != 0U)
    {
      if (weight_centi_kg[channel] <= GAIT_ACTIVE_OFF_CENTI_KG)
      {
        gait_point_active[channel] = 0U;
      }
    }
    else if (weight_centi_kg[channel] >= GAIT_ACTIVE_ON_CENTI_KG)
    {
      gait_point_active[channel] = 1U;
    }

    active_count += gait_point_active[channel];
  }

  /* Point groups follow the user's sensor layout: forefoot 1/2/6,
   * heel 3/4/5, and left outer edge 7/8. */
  forefoot_count = (uint8_t)(gait_point_active[0U]
                   + gait_point_active[1U] + gait_point_active[5U]);
  heel_count = (uint8_t)(gait_point_active[2U]
               + gait_point_active[3U] + gait_point_active[4U]);
  lateral_count = (uint8_t)(gait_point_active[6U]
                  + gait_point_active[7U]);
  forefoot_active = (forefoot_count != 0U);
  heel_active = (heel_count != 0U);
  lateral_active = (lateral_count != 0U);
  any_active = (active_count != 0U);
  full_contact = (uint8_t)(forefoot_active && lateral_active && heel_active
                 && (active_count >= 5U));

  switch (gait_state)
  {
    case GAIT_STATE_FULL_CONTACT:
      if (!forefoot_active && heel_active)
      {
        candidate = GAIT_STATE_FOREFOOT_LIFT;
      }
      break;

    case GAIT_STATE_FOREFOOT_LIFT:
      if (!any_active)
      {
        candidate = GAIT_STATE_SUSPENDED;
      }
      else if (full_contact)
      {
        candidate = GAIT_STATE_FULL_CONTACT;
      }
      break;

    case GAIT_STATE_SUSPENDED:
      if (full_contact)
      {
        candidate = GAIT_STATE_FULL_CONTACT;
      }
      else if (heel_active && !forefoot_active)
      {
        candidate = GAIT_STATE_HEEL_STRIKE;
      }
      break;

    case GAIT_STATE_HEEL_STRIKE:
      if (full_contact)
      {
        candidate = GAIT_STATE_FULL_CONTACT;
      }
      else if (!any_active)
      {
        candidate = GAIT_STATE_SUSPENDED;
      }
      break;

    default:
      gait_state = GAIT_STATE_SUSPENDED;
      gait_pending_state = GAIT_STATE_SUSPENDED;
      gait_pending_frames = 0U;
      break;
  }

  if (candidate != gait_state)
  {
    if (candidate != gait_pending_state)
    {
      gait_pending_state = candidate;
      gait_pending_frames = 1U;
    }
    else if (gait_pending_frames < GAIT_DEBOUNCE_FRAMES)
    {
      gait_pending_frames++;
    }

    if (gait_pending_frames >= GAIT_DEBOUNCE_FRAMES)
    {
      gait_state = candidate;
      gait_pending_state = gait_state;
      gait_pending_frames = 0U;
      state_changed = 1U;
      if (gait_state == GAIT_STATE_FOREFOOT_LIFT)
      {
        gait_cycle_armed = 1U;
      }
      if (gait_state == GAIT_STATE_FULL_CONTACT)
      {
        if ((previous_state == GAIT_STATE_HEEL_STRIKE)
            && (gait_cycle_armed != 0U))
        {
          /* Count only after heel strike, never on startup or aborted lift. */
          gait_step_count++;
        }
        gait_cycle_armed = 0U;
      }
    }
  }
  else
  {
    gait_pending_state = gait_state;
    gait_pending_frames = 0U;
  }

  return state_changed;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  uint32_t next_sample_tick;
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
  MX_ADC_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ADC calibration; PA0~PA7 are acquired as one DMA frame. */
  if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK)
  {
    Error_Handler();
  }
  next_sample_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    int uart_length;
    int formatted_length;
    uint8_t channel;
    uint16_t weight_centi_kg[ADC_CHANNEL_COUNT];
    uint32_t total_centi_kg = 0U;

    if (adc_frame_error != 0U)
    {
      adc_frame_error = 0U;
      adc_frame_ready = 0U;
      adc_frame_busy = 0U;
      (void)HAL_ADC_Stop_DMA(&hadc);
    }

    if ((adc_frame_busy == 0U) && (adc_frame_ready == 0U))
    {
      if ((int32_t)(HAL_GetTick() - next_sample_tick) < 0)
      {
        __WFI();
        continue;
      }
      if (HAL_ADC_Start_DMA(&hadc, (uint32_t *)adc_dma_values,
                            ADC_CHANNEL_COUNT) != HAL_OK)
      {
        Error_Handler();
      }
      adc_frame_busy = 1U;
    }

    if (adc_frame_ready == 0U)
    {
      __WFI();
      continue;
    }

    if (HAL_ADC_Stop_DMA(&hadc) != HAL_OK)
    {
      Error_Handler();
    }
    adc_frame_ready = 0U;
    adc_frame_busy = 0U;

    for (channel = 0U; channel < ADC_CHANNEL_COUNT; channel++)
    {
      uint32_t voltage_mv = ((uint32_t)adc_dma_values[channel] * ADC_VREF_MV
                           + (ADC_MAX_VALUE / 2U)) / ADC_MAX_VALUE;
      weight_centi_kg[channel] = SensorVoltageToCentiKg(
                                  voltage_mv,
                                  sensor_voltage_table_mv[channel]);
      total_centi_kg += weight_centi_kg[channel];
    }

    (void)GaitStateUpdate(weight_centi_kg);
    uart_length = 0;
    for (channel = 0U; channel < ADC_CHANNEL_COUNT; channel++)
    {
      formatted_length = snprintf(&uart_tx_buffer[uart_length],
                                  sizeof(uart_tx_buffer) - (size_t)uart_length,
                                  "%s%u",
                                  (channel == 0U) ? "" : ",",
                                  (unsigned int)adc_dma_values[channel]);
      if ((formatted_length < 0)
          || (formatted_length >= (int)(sizeof(uart_tx_buffer) - (size_t)uart_length)))
      {
        Error_Handler();
      }
      uart_length += formatted_length;
    }
    formatted_length = snprintf(&uart_tx_buffer[uart_length],
                                sizeof(uart_tx_buffer) - (size_t)uart_length,
                                ",%lu.%02lu,%u\r\n",
                                (unsigned long)(total_centi_kg / 100U),
                                (unsigned long)(total_centi_kg % 100U),
                                (unsigned int)gait_state);
    if ((formatted_length < 0)
        || (formatted_length >= (int)(sizeof(uart_tx_buffer) - (size_t)uart_length)))
    {
      Error_Handler();
    }
    uart_length += formatted_length;

    HAL_UART_Transmit(&huart1, (uint8_t *)uart_tx_buffer,
                      (uint16_t)uart_length, HAL_MAX_DELAY);

    next_sample_tick += ADC_SAMPLE_PERIOD_MS;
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI14;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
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
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
