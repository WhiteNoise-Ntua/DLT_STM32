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
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <MadgwickAHRS.h>
#include <AltFK.h>
#include <BME280.h>
#include <math.h>
/* MERGED (SD logger): */
#include <string.h>
#include <stdio.h>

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

COM_InitTypeDef BspCOMInit;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
const float GRAVITY = 9.80665f;
const float CALIBRATION_ACCEL_TOLERANCE = 0.15f * GRAVITY;
const float CALIBRATION_GYRO_MAX_DPS = 5.0f;

/* MERGED (SD logger) variables ---------------------------------------------*/
static uint8_t sd_write_disabled = 0U;

#define SD_TEST_BUF_SIZE 8U
static uint32_t test_log_buf[SD_TEST_BUF_SIZE];
static volatile uint16_t test_log_w = 0;
static uint16_t test_log_r = 0;
static volatile uint32_t test_log_overruns = 0;
static uint16_t test_log_max_depth = 0;

#define SD_TEST_ROWS_PER_SERVICE 8U
static uint32_t test_last_flush_ms = 0;
static uint32_t test_flush_count = 0;
static uint32_t test_consumed_total = 0;

static uint8_t test_sd_ok = 0;

static uint8_t sd_dummy_ready = 0;

static FATFS sd_fs;
static FIL altlog_file;
static uint8_t sd_mounted = 0U;
static uint8_t altlog_open = 0U;
static uint32_t altlog_unsynced_lines = 0U;
static uint32_t altlog_last_sync_ms = 0U;
static FIL recovery_file;
static uint8_t recovery_open = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
/* MERGED (SD logger): */
static void SD_Dummy_Check(void);

static void SD_Test_PushSample(uint32_t t_sample);

static void SD_Test_Flush(uint8_t drain_all);

static void SD_Test_Init(void);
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

/* ===================== MERGED: SD LOGGER ===================== */
static FRESULT SD_Logger_OpenAltLog(uint8_t reset_in_flight)
{
  FRESULT res;

  res = f_mount(&sd_fs, USERPath, 1);
  if (res != FR_OK)
  {
    sd_mounted = 0U;
    return res;
  }
  sd_mounted = 1U;

  if (reset_in_flight == 0U)
  {
    (void)f_unlink("altlog.csv");
  }

  res = f_open(&altlog_file, "altlog.csv", FA_OPEN_ALWAYS | FA_WRITE);
  if (res != FR_OK)
  {
    altlog_open = 0U;
    return res;
  }
  altlog_open = 1U;

  if (f_size(&altlog_file) > 0U)
  {
    res = f_lseek(&altlog_file, f_size(&altlog_file));
    if (res != FR_OK)
    {
      return res;
    }
    if (reset_in_flight != 0U)
    {
      UINT bw = 0U;
      const char *msg = "# --- IN-FLIGHT RESET ---\r\n";
      (void)f_write(&altlog_file, msg, (UINT)strlen(msg), &bw);
    }
  }
  else
  {
    UINT bw = 0U;
    const char *hdr = "time_ms,alt_m\r\n";
    (void)f_write(&altlog_file, hdr, (UINT)strlen(hdr), &bw);
  }

  return f_sync(&altlog_file);
}

static FRESULT SD_Logger_AppendAltLog(uint32_t time_ms, float alt_m)
{
  char line[64];
  UINT bw = 0U;
  FRESULT res;
  uint32_t now_ms;

  if (altlog_open == 0U)
  {
    return FR_NOT_READY;
  }

  int len = snprintf(line, sizeof(line), "%lu,%.2f\r\n",
                     (unsigned long)time_ms, (double)alt_m);
  if ((len <= 0) || ((size_t)len >= sizeof(line)))
  {
    return FR_INVALID_PARAMETER;
  }

  res = f_write(&altlog_file, line, (UINT)len, &bw);
  if (res != FR_OK)
  {
    return res;
  }
  if (bw != (UINT)len)
  {
    return FR_DISK_ERR;
  }

  altlog_unsynced_lines++;
  now_ms = HAL_GetTick();

  if ((altlog_unsynced_lines >= 50U) ||
      ((now_ms - altlog_last_sync_ms) >= 1000U))
  {
    res = f_sync(&altlog_file);
    if (res == FR_OK)
    {
      altlog_unsynced_lines = 0U;
      altlog_last_sync_ms = now_ms;
    }
    return res;
  }

  return FR_OK;
}

static void SD_Logger_CloseAltLog(uint8_t unmount)
{
  if (altlog_open != 0U)
  {
    (void)f_sync(&altlog_file);
    (void)f_close(&altlog_file);
    altlog_open = 0U;
    altlog_unsynced_lines = 0U;
  }

  if ((unmount != 0U) && (sd_mounted != 0U))
  {
    (void)f_mount(NULL, USERPath, 0);
    sd_mounted = 0U;
  }
}

static FRESULT SD_Logger_OpenRecoveryLog(void)
{
  FRESULT res;
  UINT bw = 0U;

  if (sd_mounted == 0U)
  {
    return FR_NOT_READY;
  }

  res = f_open(&recovery_file, "recovery_events.csv", FA_OPEN_ALWAYS | FA_WRITE);
  if (res != FR_OK)
  {
    recovery_open = 0U;
    return res;
  }
  recovery_open = 1U;

  if (f_size(&recovery_file) > 0U)
  {
    res = f_lseek(&recovery_file, f_size(&recovery_file));
    if (res != FR_OK)
    {
      return res;
    }
  }
  else
  {
    const char *hdr = "time_ms,event\r\n";
    res = f_write(&recovery_file, hdr, (UINT)strlen(hdr), &bw);
    if (res != FR_OK)
    {
      return res;
    }
  }

  return f_sync(&recovery_file);
}

static FRESULT SD_Logger_LogRecoveryEvent(uint32_t time_ms, const char *event_name)
{
  char line[96];
  UINT bw = 0U;
  FRESULT res;
  int len;

  if ((recovery_open == 0U) || (event_name == NULL))
  {
    return FR_NOT_READY;
  }

  len = snprintf(line, sizeof(line), "%lu,%s\r\n",
                 (unsigned long)time_ms, event_name);
  if ((len <= 0) || ((size_t)len >= sizeof(line)))
  {
    return FR_INVALID_PARAMETER;
  }

  res = f_write(&recovery_file, line, (UINT)len, &bw);
  if (res != FR_OK)
  {
    return res;
  }
  if (bw != (UINT)len)
  {
    return FR_DISK_ERR;
  }

  return f_sync(&recovery_file);
}

static void SD_Logger_CloseAll(uint8_t unmount)
{
  if (recovery_open != 0U)
  {
    (void)f_sync(&recovery_file);
    (void)f_close(&recovery_file);
    recovery_open = 0U;
  }

  SD_Logger_CloseAltLog(unmount);
}
/* =================== END MERGED: SD LOGGER =================== */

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

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_FATFS_Init();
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

  /* ---- MERGED: SD logger init ---- */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
  sd_dummy_ready = 1;
  SD_Dummy_Check();

  SD_Test_PushSample(HAL_GetTick());

  SD_Test_Flush(0U);

  SD_Test_Init();

  FRESULT sd_res = SD_Logger_OpenAltLog(0U);
    (void)sd_res;

    if ((sd_res == FR_OK) && (sd_mounted != 0U))
    {
      FRESULT rec_res = SD_Logger_OpenRecoveryLog();
      (void)rec_res;
      if (rec_res == FR_OK)
      {
        (void)SD_Logger_LogRecoveryEvent(HAL_GetTick(), "BOOT");
      }
    }
  /* ---- END MERGED: SD logger init ---- */

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_BLUE);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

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

    /* ---- MERGED: SD logger service ---- */
    {
      static uint32_t last_sample_ms = 0U;
      static uint32_t last_service_ms = 0U;

      uint32_t now_ms = HAL_GetTick();

      if ((now_ms - last_sample_ms) >= 100U)
      {
        last_sample_ms = now_ms;
        SD_Test_PushSample(now_ms);
      }

      if ((now_ms - last_service_ms) >= 200U)
      {
        last_service_ms = now_ms;
        SD_Test_Flush(0U);
      }
    }
    /* ---- END MERGED: SD logger service ---- */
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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : SD_CS_Pin */
  GPIO_InitStruct.Pin = SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* ===================== MERGED: SD TEST HELPERS ===================== */
static void SD_Dummy_Check(void)
{
  extern SPI_HandleTypeDef hspi1;
  (void)hspi1;
}

static void SD_Test_PushSample(uint32_t t_sample)
{
  uint16_t next = (uint16_t)((test_log_w + 1U) & (SD_TEST_BUF_SIZE - 1U));
  if (next == test_log_r)
  {
    test_log_overruns++;
    return;
  }

  test_log_buf[test_log_w] = t_sample;
  test_log_w = next;

  uint16_t depth = (uint16_t)((test_log_w - test_log_r) & (SD_TEST_BUF_SIZE - 1U));
  if (depth > test_log_max_depth)
  {
    test_log_max_depth = depth;
  }
}

static void SD_Test_Flush(uint8_t drain_all)
{
  uint16_t local_r = test_log_r;
  uint16_t local_w = test_log_w;
  uint8_t rows_written = 0;

  if ((sd_mounted == 0U) || (altlog_open == 0U) || (sd_write_disabled != 0U))
  {
    return;
  }

  while ((local_r != local_w) &&
         ((drain_all != 0U) || (rows_written < SD_TEST_ROWS_PER_SERVICE)))
  {
    uint32_t sample = test_log_buf[local_r];

    FRESULT wres = SD_Logger_AppendAltLog(sample, (float)rows_written * 0.5f);
    if (wres != FR_OK)
    {
      (void)SD_Logger_LogRecoveryEvent(HAL_GetTick(), "SD_WRITE_ERR");
      SD_Logger_CloseAll(1U);
      sd_write_disabled = 1U;
      break;
    }

    test_consumed_total++;
    local_r = (uint16_t)((local_r + 1U) & (SD_TEST_BUF_SIZE - 1U));
    rows_written++;
  }

  test_log_r = local_r;

  uint32_t now_ms = HAL_GetTick();
  if ((drain_all != 0U) || ((now_ms - test_last_flush_ms) > 1000U))
  {
    test_flush_count++;
    test_last_flush_ms = now_ms;
  }
}

static void SD_Test_Init(void)
{
  /* Χωρίς κάρτα προς το παρόν, το αφήνουμε κλειστό/μη έτοιμο. */
  test_sd_ok = 0;
}
/* =================== END MERGED: SD TEST HELPERS =================== */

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
