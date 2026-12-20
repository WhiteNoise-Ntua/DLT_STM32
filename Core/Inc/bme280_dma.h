/*
 * bme280_dma.h
 *
 *  Created on: Dec 20, 2026
 *      Author: ZARO
 */
#ifndef BME280_DMA_H
#define BME280_DMA_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

#define BME280_I2C_ADDR_GND      (0x76U)   // SDO einai GND
#define BME280_I2C_ADDR_VDDIO    (0x77U)   // SDO einai VDDIO

// Registers ΓΙΑ ΤΟΝ BME280
#define BME280_REG_ID            (0xD0U)   // Chip ID Register
#define BME280_REG_RESET         (0xE0U)   // Reset Register (Αυτόματο Sleep Mode)
#define BME280_REG_CTRL_HUM      (0xF2U)   // Υγρασία Register
#define BME280_REG_CTRL_MEAS     (0xF4U)   // Ρυθμμίσεις πίεσης - θερμοκρασίας και mode αισθητήρα (00 idle, 10-01 forced, 11 normal)
#define BME280_REG_CONFIG        (0xF5U)   // Ρυθμίσεις Standby - IIR - 3-wire SPI

#define BME280_REG_TEMP_MSB      (0xFAU)   // REGISTERS ΓΙΑ RAW ADC DATA TEMP & PRESS
#define BME280_REG_TEMP_LSB      (0xFBU)
#define BME280_REG_TEMP_XLSB     (0xFCU)
#define BME280_REG_PRESS_MSB     (0xF7U)
#define BME280_REG_PRESS_LSB     (0xF8U)
#define BME280_REG_PRESS_XLSB    (0xF9U)

// Τιμές που ΠΡΕΠΕΙ ΝΑ ΠΕΡΙΜΕΝΩ ΝΑ ΑΠΡΩ ΑΠΟ ΤΑ REGISTERS
#define BME280_CHIP_ID_EXPECTED  (0x60U)
#define BME280_SOFT_RESET_CMD    (0xB6U)

#define BME280_REG_CALIB_00      (0x88U)   // 24 bytes
#define BME280_CALIB_TP_LEN      (24U)

// Δομή για τις διορθωτικές σταθερές του Calibration
typedef struct
{
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;

    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;

    int32_t  t_fine;
} BME280_Calib_t;

typedef struct
{
    uint8_t i2c_addr_7bit;   // BME280_I2C_ADDR_GND ή BME280_I2C_ADDR_VDDIO
    uint8_t config_val;      // Τιμή για τον καταχωρητή config (0xF5)
    uint8_t ctrl_meas_val;   // Τιμή για τον ctrl_meas (0xF4): osrs_t | osrs_p | mode
    uint32_t timeout_ms;     // Timeout (ms) για τις κλήσεις HAL I2C
} BME280_InitCfg_t;

typedef struct
{
    uint8_t i2c_addr_7bit;   // BME280_I2C_ADDR_GND ή BME280_I2C_ADDR_VDDIO
    uint32_t raw_temp;         // Τα raw δεδομένα Θερμοκρασίας που μας δίνει ο Register
    uint32_t raw_press;		    // Τα raw δεδομένα πίεσης που μας δίνει ο Register
    uint32_t timeout_ms;     // Timeout (ms) για τις κλήσεις HAL I2C
} BME280_Data;

//Για παρακολούθηση της κατάστασης της μεταφοράς dma
typedef enum
{
    BME280_DMA_IDLE = 0,
    BME280_DMA_BUSY,
    BME280_DMA_DONE,
    BME280_DMA_ERROR
} BME280_DMA_State_t;

#ifdef __cplusplus
extern "C" {
#endif

// Init-RawData-Calibration-conversion
HAL_StatusTypeDef BME280_Init_DMA(I2C_HandleTypeDef *hi2c, const BME280_InitCfg_t *cfg);
HAL_StatusTypeDef BME280_GetSensors_DMA(I2C_HandleTypeDef *hi2c, BME280_Data *data);
HAL_StatusTypeDef BME280_ReadCalib_DMA(I2C_HandleTypeDef *hi2c, uint8_t addr_7bit, uint32_t timeout_ms, BME280_Calib_t *cal);
double BME280_GetTemp_C_DMA(int32_t raw_temp_20bit, BME280_Calib_t *cal);
double BME280_GetPress_Pa_DMA(int32_t raw_press_20bit, const BME280_Calib_t *cal);

BME280_DMA_State_t BME280_GetDMAState(void); //Να ξερουμε την τρεχουσα κατασταση
void BME280_ClearDMAState(void);//Να επαναφερουμε την κατασταση σε idle επειτα απο done ή χειρισμο σφαλματος

void BME280_onMemRxCplt(I2C_HandleTypeDef *hi2c); //ξεχωριστο callback για BME280
void BME280_onError(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* BME280_DMA_H */
