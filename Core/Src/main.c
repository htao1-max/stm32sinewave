/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/**
 * 3 bit table:
 * 				000 : amplhalf1 + phase0
 * 				001 : amplhalf1 + phase1
 * 				010 : amplhalf1 + phase2
 * 				011 : amplhalf1 + phase3
 * 				100 : amplhalf2 + phase0
 * 				101 : amplhalf2 + phase1
 * 				110 : amplhalf2 + phase2
 * 				111 : amplhalf2 + phase3
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 */











/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <math.h>
#include <string.h>
extern USBD_HandleTypeDef hUsbDeviceFS;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SAMPLE_FREQ 40000
//#define DMA_BUFFER_SIZE 32U
#define OUTPUT_MID 2048.0f
#define freq 880
#define freq1 880.0f
#define freq2 1760.0f



/* --- LUT + phase accumulator globals --- */
#define TABLE_SIZE       1024U
#define PHASE_BITS       32U
#define PHASE_SHIFT      (PHASE_BITS - 10U)  // 32 - log2(TABLE_SIZE) => 22
#define DAC_MID          2048.0f
#define DMA_BUFFER_SIZE  64U

/* Precomputed steps for 40 kHz sample rate */
#define PHASE_SCALE      4294967296ULL
//#define STEP1            94489281UL      // for 880 Hz
//#define STEP2            188978561UL     // for 1760 Hz

//static float sin_table[TABLE_SIZE];
static int16_t sin_table_i[TABLE_SIZE];
static uint32_t phase1 = 0, phase2 = 0;
static uint32_t step1, step2;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac1;
DMA_HandleTypeDef hdma_dac1_ch1;

TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */

uint8_t dac_running = 0;
uint8_t dac_enable = 1;
uint8_t amp_half = 3;
uint8_t phase = 0;
const float two_pi = 2 * M_PI;

uint32_t cb_cnt = 0;
uint32_t cb_full = 0;
uint32_t cb_half = 0;

uint16_t dma_buffer[2 * DMA_BUFFER_SIZE];

float angle = 0;
float angle_change = freq * (2 * M_PI / SAMPLE_FREQ);
float angleFreq1 = 0;
float angle_changeFreq1 = freq1 * (2* M_PI / SAMPLE_FREQ);
float angleFreq2 = 0;
float angle_changeFreq2 = freq2 * (2* M_PI / SAMPLE_FREQ);



volatile uint8_t dac_half_done = 0;
volatile uint8_t dac_full_done = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM6_Init(void);
static void MX_DAC1_Init(void);
/* USER CODE BEGIN PFP */
void wait_for_usb_ready(void) {
    while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        HAL_Delay(100);
    }
}

//void init_sine_table(void)
//{
//    for (uint32_t i = 0; i < TABLE_SIZE; ++i) {
//        sin_table[i] = sinf(2.0f * M_PI * (float)i / (float)TABLE_SIZE);
//    }
//}

void init_sine_table(void)
{
    for (uint32_t i = 0; i < TABLE_SIZE; ++i) {
        float v = sinf(2.0f * M_PI * (float)i / (float)TABLE_SIZE);
        sin_table_i[i] = (int16_t)roundf(v * 2047.0f);
    }
}




static inline uint32_t freq_to_step(float f, uint32_t sample_rate) {

    return (uint32_t)((double)PHASE_SCALE * f / sample_rate + 0.5);
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
inline void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == htim6.Instance) {
        ++cb_cnt;
    }
}

//static inline void do_dac(uint16_t *buffer){
//    for(int i = 0; i < DMA_BUFFER_SIZE; ++i){
//    	float s1 = sinf(angleFreq1);
//		float s2 = dac_enable ? sinf(angleFreq2) : s1;  // Only include freq2 if enabled
//
//		float sample = (s1 + s2) * 0.5f;
////    	float sample = (sinf(angleFreq1) + sinf(angleFreq2)) * 0.5f;
//        //buffer[i] = (uint16_t)(OUTPUT_MID + OUTPUT_MID * (sinf(angleFreq1) + sinf(angleFreq2)) / 2.0) ;
//        buffer[i] = (uint16_t)(OUTPUT_MID + OUTPUT_MID * sample);
//        angleFreq1 += angle_changeFreq1;
//        angleFreq2 += angle_changeFreq2;
//        if (angleFreq1 >= two_pi)
//            angleFreq1 -= two_pi;
//        if (angleFreq2 >= two_pi)
//            angleFreq2 -= two_pi;
//    }
//}

//static inline void do_dac(uint16_t *buffer)
//{
//    for (uint32_t i = 0; i < DMA_BUFFER_SIZE; ++i)
//    {
//        /* table index is top 10 bits of 32-bit phase */
//        float s1 = sin_table[phase1 >> PHASE_SHIFT];
//        float s2 = sin_table[phase2 >> PHASE_SHIFT];
//
//        float sample;
//        if (dac_enable) {
//            sample = 0.5f * (s1 + s2);
//        } else {
//            sample = s1;
//        }
//
//        /* convert -1..1 to 0..4095 (12-bit DAC around mid) */
//        buffer[i] = (uint16_t)(DAC_MID + DAC_MID * sample);
//
//        /* advance phases */
//        phase1 += step1;
//        phase2 += step2;
//    }
//}


static inline void do_dac(uint16_t *buffer)
{
    for (uint32_t i = 0; i < DMA_BUFFER_SIZE; ++i)
    {
        uint32_t idx1 = phase1 >> PHASE_SHIFT;
        uint32_t idx2 = phase2 >> PHASE_SHIFT;

        int32_t s1 = sin_table_i[idx1];

        int32_t s2 = sin_table_i[(idx2 + (phase* TABLE_SIZE) / 4) % TABLE_SIZE];

        switch (amp_half){
			case 1:
				s2 = s2 / 2;
				break;
			case 2:
				s2 = s2 / 4;
				break;
			case 3:
				s2 = s2 / 8;
				break;
			default:
				s2 = s2;
        }

        int32_t out;
        if (dac_enable) {
            out = (s1 + s2) / 2;  // still -2047..2047
//          out = s2;
        }
        else {

             out = s1;
        }

//        out = s2;// 3 bit comm only

        out = out / 2;
        buffer[i] = (uint16_t)(2048 + out); // 12-bit centered at 2048

        phase1 += step1;
        phase2 += step2;
    }
//    amp_half = 3;		//3 bit comm only
//    phase = 0;      //3 bit comm only

}



inline void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
//    ++cb_full;
    do_dac(&dma_buffer[DMA_BUFFER_SIZE]);
	(void)hdac;
	dac_full_done = 1;
}

inline void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
//    ++cb_half;
    do_dac(&dma_buffer[0]);
	(void)hdac;
	dac_half_done = 1;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	HAL_Init();
	  SystemClock_Config();
	  init_sine_table();
	  MX_GPIO_Init();
	  MX_DMA_Init();
	  MX_USB_Device_Init();
	  MX_TIM6_Init();
	  MX_DAC1_Init();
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
  MX_DMA_Init();
  MX_USB_Device_Init();
  MX_TIM6_Init();
  MX_DAC1_Init();
  /* USER CODE BEGIN 2 */
	  step1 = (uint32_t)((double)PHASE_SCALE * (double)freq1 / (double)SAMPLE_FREQ + 0.5);
	  step2 = (uint32_t)((double)PHASE_SCALE * (double)freq2 / (double)SAMPLE_FREQ + 0.5);

  HAL_TIM_Base_Start_IT(&htim6);
  wait_for_usb_ready();

  char msg[] = "Hello from STM32 over USB!\r\n";
  CDC_Transmit_FS((uint8_t*)msg, strlen(msg));
//  do_dac(&dma_buffer[0]);
//  do_dac(&dma_buffer[DMA_BUFFER_SIZE]);

  HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (uint32_t*)&dma_buffer, 2 * DMA_BUFFER_SIZE, DAC_ALIGN_12B_R);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /* ensure init_sine_table() has been called before entering loop */
  /* ensure MX_USB_DEVICE_Init(); has been called and USB device is ready */

  uint32_t last_tick = HAL_GetTick();   //this is for constant pinging

  while (1)
  {

//	  printf("dac_enable: %d, amp_half: %d", dac_enable, amp_half);

	  /* Send Ping every 1000 ms (USB safe) */
	  if (HAL_GetTick() - last_tick >= 1000U)
      {
          last_tick = HAL_GetTick();
//          uint8_t msg[] = "Ping\r\n";
          uint8_t msg[] = "E:X A:X\r\n";  // Template
          msg[2] = '0' + dac_enable;      // Convert 0/1 to '0'/'1'
          msg[6] = '0' + amp_half;        // Convert 0-3 to '0'-'3'
          CDC_Transmit_FS(msg, sizeof(msg) - 1);
      }

//      /* If DMA half finished — fill that half in main context */
//      if (dac_half_done)
//      {
//          dac_half_done = 0;
//          do_dac(&dma_buffer[0]);
//      }
//
//      /* If DMA full finished — fill upper half in main context */
//      if (dac_full_done)
//      {
//          dac_full_done = 0;
//          do_dac(&dma_buffer[DMA_BUFFER_SIZE]);
//      }

      /* yield to interrupts to keep USB responsive; very short, safe */
      __WFI();   // wait for interrupt, or use HAL_Delay(1);
  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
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
}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 16-1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 24;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
