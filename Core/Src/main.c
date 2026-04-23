/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SIM_SAMPLES_PER_CYCLE   156U
#define SIM_PHASE_SHIFT_B       (SIM_SAMPLES_PER_CYCLE / 3U)
#define SIM_PHASE_SHIFT_C       ((SIM_SAMPLES_PER_CYCLE * 2U) / 3U)
#define SIM_FREQ_HZ             50U
#define SIM_FRAME_RATE_HZ       (SIM_SAMPLES_PER_CYCLE * SIM_FREQ_HZ)
#define SIM_VRMS_MV             400000.0f
#define SIM_VPEAK_MV            (SIM_VRMS_MV * 1.41421356237f)
#define SIM_BINARY_SYNC         0xA5U
#define SIM_BINARY_PACKET_SIZE  10U
#define SIM_BINARY_PAYLOAD_SIZE 8U
#define SIM_BINARY_SCALE_MV     10
#define SIM_BINARY_CODE_MAX     131071
#define SIM_BINARY_CODE_MIN     (-131072)
#define SIM_TX_TIMEOUT_MS       10U
#define SIM_UART_BAUD           960000U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static int32_t sim_wave_lut[SIM_SAMPLES_PER_CYCLE];
static uint8_t sim_wave_ready = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void SIM_EnableCycleCounter(void);
static void SIM_InitWaveform(void);
static uint8_t SIM_Checksum(const uint8_t *payload, uint32_t length);
static uint32_t SIM_EncodeSampleMv(int32_t sample_mv);
static uint16_t SIM_BuildPacket(uint32_t sample_index, uint8_t *packet, uint32_t packet_size);
static void SIM_ProcessTx(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void SIM_EnableCycleCounter(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void SIM_InitWaveform(void)
{
  if (sim_wave_ready != 0U)
  {
    return;
  }

  for (uint32_t i = 0U; i < SIM_SAMPLES_PER_CYCLE; ++i)
  {
    float angle = (2.0f * 3.14159265359f * (float)i) / (float)SIM_SAMPLES_PER_CYCLE;
    float sample = SIM_VPEAK_MV * sinf(angle);
    sim_wave_lut[i] = (int32_t)((sample >= 0.0f) ? (sample + 0.5f) : (sample - 0.5f));
  }

  sim_wave_ready = 1U;
}

static uint8_t SIM_Checksum(const uint8_t *payload, uint32_t length)
{
  uint8_t checksum = 0U;

  for (uint32_t i = 0U; i < length; ++i)
  {
    checksum ^= payload[i];
  }

  return checksum;
}

static uint32_t SIM_EncodeSampleMv(int32_t sample_mv)
{
  int32_t scaled = (sample_mv >= 0) ? ((sample_mv + 5) / SIM_BINARY_SCALE_MV)
                                   : ((sample_mv - 5) / SIM_BINARY_SCALE_MV);

  if (scaled > SIM_BINARY_CODE_MAX)
  {
    scaled = SIM_BINARY_CODE_MAX;
  }
  else if (scaled < SIM_BINARY_CODE_MIN)
  {
    scaled = SIM_BINARY_CODE_MIN;
  }

  return ((uint32_t)scaled) & 0x3FFFFU;
}

static uint16_t SIM_BuildPacket(uint32_t sample_index, uint8_t *packet, uint32_t packet_size)
{
  uint32_t index_a = sample_index % SIM_SAMPLES_PER_CYCLE;
  uint32_t index_b = (index_a + SIM_PHASE_SHIFT_B) % SIM_SAMPLES_PER_CYCLE;
  uint32_t index_c = (index_a + SIM_PHASE_SHIFT_C) % SIM_SAMPLES_PER_CYCLE;
  uint64_t payload = 0U;

  if (packet_size < SIM_BINARY_PACKET_SIZE)
  {
    return 0U;
  }

  payload |= (uint64_t)index_a;
  payload |= ((uint64_t)SIM_EncodeSampleMv(sim_wave_lut[index_a])) << 8;
  payload |= ((uint64_t)SIM_EncodeSampleMv(sim_wave_lut[index_b])) << 26;
  payload |= ((uint64_t)SIM_EncodeSampleMv(sim_wave_lut[index_c])) << 44;

  packet[0] = SIM_BINARY_SYNC;
  for (uint32_t i = 0U; i < SIM_BINARY_PAYLOAD_SIZE; ++i)
  {
    packet[1U + i] = (uint8_t)((payload >> (8U * i)) & 0xFFU);
  }
  packet[9] = SIM_Checksum(&packet[1], SIM_BINARY_PAYLOAD_SIZE);
  return SIM_BINARY_PACKET_SIZE;
}

static void SIM_ProcessTx(void)
{
  static uint8_t initialized = 0U;
  static uint32_t next_due_cycles = 0U;
  static uint32_t cycle_remainder = 0U;
  static uint32_t sample_index = 0U;
  static uint32_t heartbeat_count = 0U;
  uint32_t now_cycles = DWT->CYCCNT;
  uint32_t hclk_hz = HAL_RCC_GetHCLKFreq();
  uint8_t frame[SIM_BINARY_PACKET_SIZE];
  uint16_t frame_len;

  if (initialized == 0U)
  {
    next_due_cycles = now_cycles;
    initialized = 1U;
  }

  if ((int32_t)(now_cycles - next_due_cycles) < 0)
  {
    return;
  }

  frame_len = SIM_BuildPacket(sample_index, frame, sizeof(frame));
  if (frame_len > 0U)
  {
    if (HAL_UART_Transmit(&huart2, (uint8_t *)frame, frame_len, SIM_TX_TIMEOUT_MS) != HAL_OK)
    {
      Error_Handler();
    }
  }

  sample_index++;
  cycle_remainder += hclk_hz;
  next_due_cycles += cycle_remainder / SIM_FRAME_RATE_HZ;
  cycle_remainder %= SIM_FRAME_RATE_HZ;

  heartbeat_count++;
  if (heartbeat_count >= (SIM_FRAME_RATE_HZ / 2U))
  {
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    heartbeat_count = 0U;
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  SIM_EnableCycleCounter();
  SIM_InitWaveform();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    SIM_ProcessTx();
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = SIM_UART_BAUD;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
