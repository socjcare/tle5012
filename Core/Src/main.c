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
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "stdbool.h"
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
SPI_HandleTypeDef hspi3;
DMA_HandleTypeDef hdma_spi3_rx;
DMA_HandleTypeDef hdma_spi3_tx;

/* USER CODE BEGIN PV */
typedef struct __attribute__((packed)) {
    uint16_t safety;
    uint16_t angle;
    uint16_t speed;
    uint16_t revolutions;
    // add more uint16_t fields if your ND expects more words
} tle_pkt_t;

volatile tle_pkt_t pkt;
static uint16_t reg_word;

volatile enum { TLE_IDLE, TLE_TX, TLE_RX, TLE_DONE, TLE_ERR } tle_state = TLE_IDLE;

static inline void CS_L(void){ HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_RESET); }
static inline void CS_H(void){ HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_SET); }

uint32_t absolute_position=0,adder;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI3_Init(void);
/* USER CODE BEGIN PFP */
uint8_t pkt_crc8(uint8_t crc/*CRC_SEED=0xFF*/, uint8_t *data, uint8_t length)
{
    int16_t i, bit;

    for (i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (bit = 0; bit < 8; bit++)
        {
            if ((crc & 0x80) != 0)
            {
                crc <<= 1;
                crc ^= 0x1D; //CRC_POLYNOMIAL=0x1D;
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3) return;
    if (tle_state != TLE_TX) return;

    tle_state = TLE_RX;

    const uint16_t len = sizeof(pkt) / sizeof(uint16_t);
   SPI_1LINE_RX(&hspi3);

    // 16-bit SPI => Size=len receives len 16-bit words
    if (HAL_SPI_Receive_DMA(&hspi3, (uint8_t*)&pkt, len) != HAL_OK) {
        tle_state = TLE_ERR;
        CS_H();
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3) return;
    CS_H();

    // Ensure transaction fully ended
    while (__HAL_SPI_GET_FLAG(&hspi3, SPI_FLAG_BSY)) {}

    if (__HAL_SPI_GET_FLAG(&hspi3, SPI_FLAG_OVR)) {
        (void)hspi3.Instance->DR;
        (void)hspi3.Instance->SR;
    }

    tle_state = TLE_DONE;
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3) return;
    CS_H();
    tle_state = TLE_ERR;
}


bool tle_read_start_dma(void)
{
    if (tle_state != TLE_IDLE) return false;

    const uint16_t len = sizeof(pkt) / sizeof(uint16_t);

    reg_word = (UINT16_C(1)    << 15) |   // RW=Read
               (UINT16_C(0x0)  << 11) |   // Lock
               (UINT16_C(0x0)  << 10) |   // UPD=Buffer
               (UINT16_C(0x02) << 4)  |   // ADDR
               (len - 1);                // ND

    tle_state = TLE_TX;
    SPI_1LINE_TX(&hspi3);
    CS_L();

    // 16-bit SPI => Size=1 sends one 16-bit word
    if (HAL_SPI_Transmit_DMA(&hspi3, (uint8_t*)&reg_word, 1) != HAL_OK) {

        tle_state = TLE_ERR;
        CS_H();
        return false;
    }
    return true;
}

static void tle_recover_spi_dma(void)
{
    // Always release CS
    CS_H();

    // Abort any ongoing SPI/DMA transfers (HAL will disable DMA requests too)
    (void)HAL_SPI_Abort(&hspi3);

    // If Abort isn't enough (rare), force-disable DMA streams
    if (hspi3.hdmarx) __HAL_DMA_DISABLE(hspi3.hdmarx);
    if (hspi3.hdmatx) __HAL_DMA_DISABLE(hspi3.hdmatx);

    // Clear SPI overrun if set (read DR then SR)
    if (__HAL_SPI_GET_FLAG(&hspi3, SPI_FLAG_OVR)) {
        (void)hspi3.Instance->DR;
        (void)hspi3.Instance->SR;
    }

    // Wait for not busy
    while (__HAL_SPI_GET_FLAG(&hspi3, SPI_FLAG_BSY)) {}

    // Optional hard reset of SPI peripheral (very effective)
    __HAL_SPI_DISABLE(&hspi3);
    __HAL_RCC_SPI3_FORCE_RESET();
    __HAL_RCC_SPI3_RELEASE_RESET();
    __HAL_SPI_ENABLE(&hspi3);

    // Reset your driver state
    tle_state = TLE_IDLE;
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

    uint8_t buf[8]; // 4 words × 2 bytes
    int i = 0;
    uint8_t crc ,temp= 0;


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
  MX_SPI3_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
////
//	  uint16_t const len = sizeof(pkt) / sizeof(uint16_t);
//	  	  uint16_t reg = (UINT16_C(  1) << 15) /* RW=Read */
//	  	               | (UINT16_C(0x0) << 11) /* Lock */
//	  	               | (UINT16_C(0x0) << 10) /* UPD=Buffer */
//	  	               | (UINT16_C(0x02) << 4) /* ADDR */
//	  	               | (len -1);            /* ND */
//	        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_RESET);
//	        HAL_SPI_Transmit( &hspi3, (uint8_t *)&reg,   1, 1000 );
//	        HAL_SPI_Receive(  &hspi3, (uint8_t *)&pkt, len, 1000 );
//	        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_SET);
//
//			pkt.angle = pkt.angle & 0x7fff;
//			printf("angle= %ld\r\n",pkt.angle);
//				HAL_Delay(50);

	  if (tle_state == TLE_IDLE && hspi3.State == HAL_SPI_STATE_READY) {

	         tle_read_start_dma();
	     }

	     if (tle_state == TLE_DONE) {
	         tle_state = TLE_IDLE;
	         // same masking you already do

	         uint16_t angle = pkt.angle & 0x7fff;

	         uint16_t speed = pkt.speed & 0x7fff;
	         uint16_t rev   = pkt.revolutions & 0x01ff;
	         uint32_t absolute_position = ((uint32_t)rev << 15) | angle;

	         printf("angle= %u, safety word: %04x\r\n", angle, (pkt.safety & 0x7000));
	     }

	     if (tle_state == TLE_ERR) {
	         tle_recover_spi_dma();
	     }
	     HAL_Delay(100);


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }  //end of while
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_1LINE;
  hspi3.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
