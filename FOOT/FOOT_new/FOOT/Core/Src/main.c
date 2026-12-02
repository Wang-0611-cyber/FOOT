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
#define VREF_MV       3300    /* ADC参考电压3.3V */
#define ADC_FULL      4095    /* 12位ADC满量程 */
#define CH_NUM        8       /* 8个压力传感器 */
#define CAL_POINTS    42      /* 电压-重量对照表的点数 */
#define SAMPLE_MS     10      /* 采样周期10ms,就是100Hz */
#define KG_ON         40      /* 判踩下的阈值0.40kg,单位0.01kg */
#define KG_OFF        25      /* 判松开的阈值0.25kg(回差防抖) */
#define DEBOUNCE      3       /* 状态切换要连续3帧一样才生效 */
#define MEDIAN_N      3       /* 步态中值滤波窗口 */
#define ZERO_FRAMES   100     /* 开机采零点的帧数,大概1秒 */
#define KG_DEADZONE   10      /* 重量小于0.10kg直接当0 */
#define TARE_LIMIT    100     /* 开机零点超过1kg说明被压着了 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
char tx_buf[192];
volatile uint16_t adc_buf[CH_NUM];   /* DMA搬进来的8路ADC值 */
volatile uint8_t adc_ready;
volatile uint8_t adc_error;
uint8_t adc_busy;

/* 步态的4个状态 */
enum { FOREFOOT = 1, SUSPEND = 2, HEEL_STRIKE = 3, FULL_CONTACT = 4 };

uint8_t gait_state = SUSPEND;
uint8_t gait_pending = SUSPEND;
uint8_t gait_pending_cnt = 0;
uint8_t step_armed = 0;          /* 是否具备计步资格 */
uint32_t step_count = 0;         /* 步数 */
uint32_t last_step_tick = 0;     /* 上一步完成的时间 */
uint16_t step_cycle_ms = 0;      /* 一步用了多少ms */
uint16_t cadence = 0;            /* 步频,步/分钟 */
uint8_t point_on[CH_NUM];        /* 每个点现在是不是被踩着 */
uint16_t adc_history[CH_NUM][MEDIAN_N];
uint8_t history_ok = 0;

/* 4.7k分压下ZNX-01的电压-重量对照表,重量单位0.01kg
   电压越低说明压得越重,中间的点是用两点实测+线性估算凑出来的 */
const uint16_t load_kg[CAL_POINTS] = {
  0, 25, 40, 50, 75, 100, 125, 150, 175, 200,
  225, 250, 275, 300, 325, 350, 375, 400, 425, 450,
  475, 500, 525, 550, 575, 600, 625, 650, 675, 700,
  725, 750, 775, 800, 825, 850, 875, 900, 925, 950,
  975, 1000
};

/* 8个通道共用同一条曲线 */
const uint16_t mv_table[CAL_POINTS] = {
  3300, 3021, 2853, 2773, 2572, 2371, 2170, 1969, 1769, 1650,
  1625, 1600, 1575, 1550, 1525, 1500, 1475, 1450, 1431, 1413,
  1394, 1375, 1356, 1338, 1319, 1300, 1290, 1280, 1270, 1260,
  1250, 1240, 1230, 1220, 1211, 1202, 1192, 1183, 1174, 1165,
  1155, 1146
};

/* 开机去皮用的变量 */
uint32_t zero_sum[CH_NUM];
uint16_t zero_offset[CH_NUM];
uint16_t tare_kg[CH_NUM];        /* 皮重:空载电压算出来的重量 */
uint32_t zero_cnt = 0;
uint8_t zero_done = 0;

/* 总重量滑动平均 */
uint16_t smooth_buf[8];
uint8_t smooth_idx = 0;

/* 标定系数,单位%,137就是乘1.37,拿体重秤对比出来的 */
const uint16_t cal_percent[CH_NUM] = { 137, 137, 137, 137, 137, 137, 137, 137 };

uint8_t send_flag = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ADC这帧采完了 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc_handle)
{
  if (adc_handle->Instance == ADC1)
    adc_ready = 1;
}

/* DMA出错 */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc_handle)
{
  if (adc_handle->Instance == ADC1)
    adc_error = 1;
}

/* 按电压查表算重量,返回0.01kg。电压低于最低点就当满量程 */
uint16_t VoltageToWeight(uint32_t mv, const uint16_t *table)
{
  int i;

  if (mv >= table[0])            /* 比空载电压还高,没压 */
    return 0;
  if (mv <= table[CAL_POINTS - 1]) /* 超过量程,返回最大值10kg */
    return load_kg[CAL_POINTS - 1];

  /* 在两个节点之间线性插值 */
  for (i = 0; i < CAL_POINTS - 1; i++)
  {
    uint32_t up = table[i];
    uint32_t down = table[i + 1];

    if (mv <= up && mv >= down)
    {
      return load_kg[i] + ((up - mv)
             * (load_kg[i + 1] - load_kg[i])
             + (up - down) / 2) / (up - down);
    }
  }
  return 0;
}

/* 3点中值滤波,滤掉偶发的尖峰。只给步态判断用,发出去的原始数据不动 */
uint16_t GetMedian(uint8_t ch, uint16_t now)
{
  uint16_t a, b, c, t;

  if (history_ok == 0)   /* 刚开机先把历史填满 */
  {
    adc_history[ch][0] = now;
    adc_history[ch][1] = now;
    adc_history[ch][2] = now;
    if (ch == CH_NUM - 1)
      history_ok = 1;
    return now;
  }

  adc_history[ch][0] = adc_history[ch][1];
  adc_history[ch][1] = adc_history[ch][2];
  adc_history[ch][2] = now;

  /* 三个数排个序,取中间那个 */
  a = adc_history[ch][0];
  b = adc_history[ch][1];
  c = adc_history[ch][2];
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

/* 步态状态机,每10ms调一次,根据8个点的重量更新状态
   4全掌->1踮脚->2悬空->3后跟落地->4,转一圈算一步 */
uint8_t UpdateGait(const uint16_t *w)
{
  uint8_t i;
  uint8_t front_cnt = 0, heel_cnt = 0, any_cnt = 0;
  uint8_t front, heel, full, any;
  uint8_t next_state = gait_state;
  uint8_t old_state = gait_state;
  uint8_t changed = 0;

  /* 每个点用回差判断:大于0.4kg算踩下,小于0.25kg算松开
     中间保持原状态,防止临界点来回跳 */
  for (i = 0; i < CH_NUM; i++)
  {
    if (point_on[i])
    {
      if (w[i] <= KG_OFF)
        point_on[i] = 0;
    }
    else if (w[i] >= KG_ON)
    {
      point_on[i] = 1;
    }
    any_cnt += point_on[i];
  }

  /* 分两组:前脚掌是通道0/1/5/6/7(鞋垫1/2/6/7/8号点)
     后跟是通道2/3/4(鞋垫3/4/5号点)
     每组只要有一个点踩到就算有效,因为每个人走路的姿势不一样 */
  front_cnt = point_on[0] + point_on[1] + point_on[5] + point_on[6] + point_on[7];
  heel_cnt = point_on[2] + point_on[3] + point_on[4];
  front = (front_cnt > 0);
  heel = (heel_cnt > 0);
  any = (any_cnt > 0);
  full = (front && heel);

  switch (gait_state)
  {
    case FULL_CONTACT:   /* 4全掌:后跟抬起变踮脚 */
      if (front && !heel)
        next_state = FOREFOOT;
      else if (!front && !heel)  /* 整只脚直接抬起来,回悬空 */
        next_state = SUSPEND;
      break;

    case FOREFOOT:       /* 1踮脚:全松开变悬空,后跟也踩了变全掌 */
      if (!any)
        next_state = SUSPEND;
      else if (full)
        next_state = FULL_CONTACT;
      break;

    case SUSPEND:        /* 2悬空:前后都踩变全掌,只有后跟变落地 */
      if (full)
        next_state = FULL_CONTACT;
      else if (heel && !front)
        next_state = HEEL_STRIKE;
      break;

    case HEEL_STRIKE:    /* 3后跟落地:前脚也踩变全掌,全松变悬空 */
      if (full)
        next_state = FULL_CONTACT;
      else if (!any)
        next_state = SUSPEND;
      break;

    default:
      gait_state = SUSPEND;
      gait_pending = SUSPEND;
      gait_pending_cnt = 0;
      break;
  }

  /* 状态切换要连续DEBOUNCE帧都指向同一个新状态才真正生效,防抖 */
  if (next_state != gait_state)
  {
    if (next_state != gait_pending)
    {
      gait_pending = next_state;
      gait_pending_cnt = 1;
    }
    else if (gait_pending_cnt < DEBOUNCE)
    {
      gait_pending_cnt++;
    }

    if (gait_pending_cnt >= DEBOUNCE)
    {
      gait_state = next_state;
      gait_pending = gait_state;
      gait_pending_cnt = 0;
      changed = 1;

      if (gait_state == FOREFOOT)
        step_armed = 1;
      /* 前脚掌压力小的时候,踮脚那一下可能达不到阈值,
         状态直接从全掌跳到悬空,这种情况也算具备计步资格 */
      if (gait_state == SUSPEND && old_state == FULL_CONTACT)
        step_armed = 1;

      /* 3后跟落地->4全掌,而且之前确实抬过脚,才算完整一步 */
      if (gait_state == FULL_CONTACT)
      {
        if (old_state == HEEL_STRIKE && step_armed)
        {
          uint32_t now = HAL_GetTick();

          step_count++;
          if (last_step_tick != 0)
          {
            uint32_t t = now - last_step_tick;
            step_cycle_ms = (t > 65000) ? 65000 : (uint16_t)t;
            cadence = 60000 / step_cycle_ms;   /* 一步的ms换算成步/分钟 */
          }
          else
          {
            cadence = 0;
          }
          last_step_tick = now;
        }
        step_armed = 0;
      }
    }
  }
  else
  {
    gait_pending = gait_state;
    gait_pending_cnt = 0;
  }

  return changed;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint32_t next_tick;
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
  HAL_ADCEx_Calibration_Start(&hadc);   /* ADC上电先校准一次 */
  next_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint16_t weight[CH_NUM];       /* 每个点的净重量,0.01kg */
    uint16_t gait_weight[CH_NUM];  /* 给步态用的,不乘标定系数 */
    uint32_t total = 0;
    uint8_t i;
    int len, n;

    /* DMA出错了就停掉重新来 */
    if (adc_error)
    {
      adc_error = 0;
      adc_ready = 0;
      adc_busy = 0;
      HAL_ADC_Stop_DMA(&hadc);
    }

    /* 到时间就启动一次ADC,8个通道用DMA一起搬 */
    if (adc_busy == 0 && adc_ready == 0)
    {
      if ((int32_t)(HAL_GetTick() - next_tick) < 0)
      {
        __WFI();
        continue;
      }
      HAL_ADC_Start_DMA(&hadc, (uint32_t *)adc_buf, CH_NUM);
      adc_busy = 1;
    }

    if (adc_ready == 0)   /* 这帧还没采完,等着 */
    {
      __WFI();
      continue;
    }

    HAL_ADC_Stop_DMA(&hadc);
    adc_ready = 0;
    adc_busy = 0;

    /* 开机先采1秒空载数据算零点(去皮),这1秒内鞋垫不能压东西 */
    if (zero_done == 0)
    {
      uint8_t ok = 1;

      for (i = 0; i < CH_NUM; i++)
        zero_sum[i] += adc_buf[i];
      zero_cnt++;
      if (zero_cnt >= ZERO_FRAMES)
      {
        for (i = 0; i < CH_NUM; i++)
        {
          uint32_t zero_mv;

          zero_offset[i] = zero_sum[i] / ZERO_FRAMES;
          /* 空载电压对应的重量当成皮重,之后每帧都减掉它 */
          zero_mv = ((uint32_t)zero_offset[i] * VREF_MV + ADC_FULL / 2) / ADC_FULL;
          tare_kg[i] = VoltageToWeight(zero_mv, mv_table);
          if (tare_kg[i] > TARE_LIMIT)  /* 开机时还压着东西,零点不对,重新采 */
            ok = 0;
        }
        if (ok)
          zero_done = 1;
        else
        {
          for (i = 0; i < CH_NUM; i++)
            zero_sum[i] = 0;
          zero_cnt = 0;
        }
      }
    }

    /* 算每个点的重量:电压查表 -> 减皮重 -> 小于0.1kg当0 */
    for (i = 0; i < CH_NUM; i++)
    {
      uint32_t mv = ((uint32_t)adc_buf[i] * VREF_MV + ADC_FULL / 2) / ADC_FULL;
      uint16_t f_adc = GetMedian(i, adc_buf[i]);
      uint32_t gait_mv = ((uint32_t)f_adc * VREF_MV + ADC_FULL / 2) / ADC_FULL;
      int32_t w = 0, wg = 0;

      if (zero_done)
      {
        w = (int32_t)VoltageToWeight(mv, mv_table) - (int32_t)tare_kg[i];
        wg = (int32_t)VoltageToWeight(gait_mv, mv_table) - (int32_t)tare_kg[i];
        if (w < 0) w = 0;
        if (wg < 0) wg = 0;
        if (w < KG_DEADZONE) w = 0;
      }

      /* 标定系数只乘在重量显示上,步态判断用原始值,阈值才对得上 */
      w = (int32_t)((uint32_t)w * cal_percent[i] / 100);
      weight[i] = (uint16_t)w;
      gait_weight[i] = (uint16_t)wg;
      total += (uint16_t)w;
    }

    /* 总重量做8帧滑动平均,显示起来平滑一点 */
    smooth_buf[smooth_idx] = (uint16_t)total;
    smooth_idx = (smooth_idx + 1) & 7;
    {
      uint32_t sum = 0;
      for (i = 0; i < 8; i++)
        sum += smooth_buf[i];
      total = sum / 8;
    }

    UpdateGait(gait_weight);

    /* 采样是100Hz,但串口隔一帧发一次(50Hz),蓝牙带宽省一半 */
    send_flag = !send_flag;
    if (send_flag)
    {
      len = 0;
      for (i = 0; i < CH_NUM; i++)
      {
        n = snprintf(tx_buf + len, sizeof(tx_buf) - len, "%s%u",
                     (i == 0) ? "" : ",", (unsigned int)adc_buf[i]);
        if (n < 0 || n >= (int)(sizeof(tx_buf) - len))
          Error_Handler();
        len += n;
      }
      /* 格式: 8路ADC,总重量kg,步态,步数,时间s,步周期s,步频 */
      n = snprintf(tx_buf + len, sizeof(tx_buf) - len,
                   ",%lu.%02lu,%u,%lu,%lu.%03lu,%lu.%03lu,%lu\r\n",
                   (unsigned long)(total / 100),
                   (unsigned long)(total % 100),
                   (unsigned int)gait_state,
                   (unsigned long)step_count,
                   (unsigned long)(HAL_GetTick() / 1000),
                   (unsigned long)(HAL_GetTick() % 1000),
                   (unsigned long)(step_cycle_ms / 1000),
                   (unsigned long)(step_cycle_ms % 1000),
                   (unsigned long)cadence);
      if (n < 0 || n >= (int)(sizeof(tx_buf) - len))
        Error_Handler();
      len += n;

      HAL_UART_Transmit(&huart1, (uint8_t *)tx_buf, (uint16_t)len, HAL_MAX_DELAY);
    }

    next_tick += SAMPLE_MS;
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
