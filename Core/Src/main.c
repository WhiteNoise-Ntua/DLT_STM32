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
#include <MadgwickAHRS.h>
#include <AltFK.h>
#include <BME280.h>
#include <math.h>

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

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

/* USER CODE BEGIN PV */
const float GRAVITY = 9.80665f;
const float CALIBRATION_ACCEL_TOLERANCE = 0.15f * GRAVITY;
const float CALIBRATION_GYRO_MAX_DPS = 5.0f;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//QUATERNION MADGWICK FILTER IMPLEMENTATION
Madgwick attitudeFilter;
bool attitudeFilterReady = false;

Quaternion initialQuaternionFromAcceleration(float axBody,
                                             float ayBody,
                                             float azBody) {
  const float accelNorm = sqrtf(axBody * axBody + ayBody * ayBody + azBody * azBody);
  if (accelNorm < 0.001f) {
    return Quaternion{1.0f, 0.0f, 0.0f, 0.0f};
  }

  const float gx = axBody / accelNorm;
  const float gy = ayBody / accelNorm;
  const float gz = azBody / accelNorm;
  const float qw = 1.0f + gz;

  if (qw < 1.0e-6f) {
    return Quaternion{0.0f, 1.0f, 0.0f, 0.0f};
  }

  const float quaternionNorm = sqrtf(qw * qw + gx * gx + gy * gy);
  return Quaternion{qw / quaternionNorm, gy / quaternionNorm,
                    -gx / quaternionNorm, 0.0f};
}

void rotateBodyToEarth(const Quaternion &bodyToEarth,
                       float axBody, float ayBody, float azBody,
                       float &axE, float &ayE, float &azE);

void rotateBodyToEarth(const Quaternion &bodyToEarth,
                       float axBody, float ayBody, float azBody,
                       float &axE, float &ayE, float &azE) {
  // q * a_body * conjugate(q). bodyToEarth must be normalized.
  const float qw = bodyToEarth.w;
  const float qx = bodyToEarth.x;
  const float qy = bodyToEarth.y;
  const float qz = bodyToEarth.z;

  const float tx = 2.0f * (qy * azBody - qz * ayBody);
  const float ty = 2.0f * (qz * axBody - qx * azBody);
  const float tz = 2.0f * (qx * ayBody - qy * axBody);

  axE = axBody + qw * tx + (qy * tz - qz * ty);
  ayE = ayBody + qw * ty + (qz * tx - qx * tz);
  azE = azBody + qw * tz + (qx * ty - qy * tx);
}
//QUATERNION MADGWICK FILTER IMPLEMENTATION OVER

// KALMAN FILTER IMPLEMENTATION: ΔΕ ΕΧΕΙ ΟΛΟΚΛΗΡΩΘΕΙ ΘΑ ΦΤΙΑΞΩ ΠΡΩΤΑ INITIALIZATION ICM & BARO.
AltKF3 altitudeFilter;
bool altitudeFilterReady = false;

void predictAltitudeWithoutImu(unsigned long nowUs) {
  if (!altitudeFilterReady) return;
  if (lastAltitudePredictUs == 0) {
    lastAltitudePredictUs = nowUs;
    return;
  }

  const unsigned long elapsedUs = nowUs - lastAltitudePredictUs;
  if (elapsedUs == 0) return;
  lastAltitudePredictUs = nowUs;

  // Split a delayed update into stable 50 ms prediction steps. Two seconds is
  // enough to bridge the IMU stale timeout without doing unbounded catch-up
  // work after a long peripheral stall.
  float remainingS = fminf(static_cast<float>(elapsedUs) * 1.0e-6f, 2.0f);
  while (remainingS > 0.0f) {
    const float stepS = fminf(remainingS, 0.05f);
    AltKF3_Predict(altitudeFilter, 0.0f, stepS);
    remainingS -= stepS;
  }
  height = altitudeFilter.h;
  velocity = altitudeFilter.v;
}
// KALMAN FILTER IMPLEMENTATION OVER

// CALIBRATION
struct ImuCalibration {
  unsigned long startedAt = 0;
  uint16_t samples = 0;
  float accelSumX = 0.0f;
  float accelSumY = 0.0f;
  float accelSumZ = 0.0f;
  float gyroSumX = 0.0f;
  float gyroSumY = 0.0f;
  float gyroSumZ = 0.0f;
};

/* H updateCAlibration καλειται απο την UpdateIMU, η οποια δε υπαρχει λογω ελλειψης αρχικοποιησης. Οταν γινει calibrationComplete = true, περναμε σε ARMED */
ImuCalibration imuCalibration;
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

void startCalibration(unsigned long now) {
  imuCalibration = {};
  imuCalibration.startedAt = now;
  calibrationComplete = false;
}

void updateCalibration(unsigned long now, float axBody, float ayBody,
                       float azBody, float gxBody, float gyBody, float gzBody) {
  if (flightStage != CALIBRATION || calibrationComplete) return; // ΠΡΕΠΕΙ ΝΑ ΕΝΣΩΜΑΤΩΘΕΙ ΚΑΙ Η FSM LOGIC

  if (!isfinite(axBody) || !isfinite(ayBody) || !isfinite(azBody) ||
      !isfinite(gxBody) || !isfinite(gyBody) || !isfinite(gzBody)) {
    imuCalibration = {};
    imuCalibration.startedAt = now;
    return;
  }

  const float accelMagnitude = sqrtf(axBody * axBody + ayBody * ayBody + azBody * azBody);
  const float gyroMagnitude = sqrtf(gxBody * gxBody + gyBody * gyBody + gzBody * gzBody);
  if (!isfinite(accelMagnitude) || !isfinite(gyroMagnitude) ||
      fabsf(accelMagnitude - GRAVITY) > CALIBRATION_ACCEL_TOLERANCE ||
      gyroMagnitude > CALIBRATION_GYRO_MAX_DPS) {
    imuCalibration = {};
    imuCalibration.startedAt = now;
    return;
  }

  imuCalibration.accelSumX += axBody;
  imuCalibration.accelSumY += ayBody;
  imuCalibration.accelSumZ += azBody;
  imuCalibration.gyroSumX += gxBody;
  imuCalibration.gyroSumY += gyBody;
  imuCalibration.gyroSumZ += gzBody;
  ++imuCalibration.samples;

  if (now - imuCalibration.startedAt < CALIBRATION_DURATION_MS ||
      imuCalibration.samples < CALIBRATION_MIN_SAMPLES) return;

  const float inverseSamples = 1.0f / static_cast<float>(imuCalibration.samples);
  const float meanAx = imuCalibration.accelSumX * inverseSamples;
  const float meanAy = imuCalibration.accelSumY * inverseSamples;
  const float meanAz = imuCalibration.accelSumZ * inverseSamples;

  gyroBiasX = imuCalibration.gyroSumX * inverseSamples;
  gyroBiasY = imuCalibration.gyroSumY * inverseSamples;
  gyroBiasZ = imuCalibration.gyroSumZ * inverseSamples;

  const Quaternion initialAttitude =
      initialQuaternionFromAcceleration(meanAx, meanAy, meanAz);
  attitudeFilter.setQuaternion(initialAttitude.w, initialAttitude.x,
                               initialAttitude.y, initialAttitude.z);
  float meanAxEarth;
  float meanAyEarth;
  float meanAzEarth;
  rotateBodyToEarth(initialAttitude, meanAx, meanAy, meanAz,
                    meanAxEarth, meanAyEarth, meanAzEarth);
  residualVerticalAcceleration = meanAzEarth - GRAVITY;
  attitudeFilterReady = true;
  calibrationComplete = true;
}

// CALIBRATION OVER


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  BME280_InitCfg_t bme_cfg = {
  		  BME280_I2C_ADDR_GND,
  		  0x00U,
  		  0x2FU,
  		  100U
  	  };

  	BME280_Calib_t bme_cal = {};

  	BME280_Data bme_raw = {
  	  BME280_I2C_ADDR_GND,
  	  0U,
  	  0U,
  	  100U
  	};

  // Initialisation
  	if (BME280_Init(&hi2c1, &bme_cfg) != HAL_OK)
  	{
  		Error_Handler();
  	}

  //Calibration
  	if (BME280_ReadCalib(&hi2c1, BME280_I2C_ADDR_GND, 100U, &bme_cal) != HAL_OK)
  	{
  		Error_Handler();
  	}

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (BME280_GetSensors(&hi2c1, &bme_raw) == HAL_OK){
		  //Πάντα πρώτα θερμοκρασία ώστε να ενημερωθεί το bme_cal.t_fine
		  double temp_c   = BME280_GetTemp_C((int32_t)bme_raw.raw_temp, &bme_cal);
		  double press_pa = BME280_GetPress_Pa((int32_t)bme_raw.raw_press, &bme_cal);
		}
		HAL_Delay(10U);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.CkperClockSelection = RCC_CLKPSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00707DBD;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_DISABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ICM40609D_CS_GPIO_Port, ICM40609D_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : ICM40609D_CS_Pin */
  GPIO_InitStruct.Pin = ICM40609D_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(ICM40609D_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    BME280_onMemRxCplt(hi2c);
    MCP9902_onMemRxCplt(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    BME280_onError(hi2c);
    MCP9902_onError(hi2c);
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
