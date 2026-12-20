/*
 * bme280_dma.cpp
 *
 *  Created on: Dec 20, 2026
 *      Author: ZARO
 */
#include "bme280_dma.h"

static volatile BME280_DMA_State_t s_dma_state = BME280_DMA_IDLE; //τρεχουσα κατασταση μεταφορας DMA
static I2C_HandleTypeDef *s_active_hi2c = NULL; //Δείκτης στο I2C handle της ενεργής μεταφοράς DMA
static BME280_Data *s_active_data = NULL; //δεικτης στο struct εξοδου για την ενεργη μεταφορα
static uint8_t s_rx_buf[6] = {0U}; //ενδιαμεσος buffer 6 bytes (πιεση + θερμ) για το RX DMA

BME280_DMA_State_t BME280_GetDMAState(void)
{
    return s_dma_state;
}

void BME280_ClearDMAState(void)
{
    s_dma_state = BME280_DMA_IDLE;
}

HAL_StatusTypeDef BME280_Init_DMA(I2C_HandleTypeDef *hi2c, const BME280_InitCfg_t *cfg)
{
    HAL_StatusTypeDef st;
    uint16_t hal_addr;

    uint8_t chip_id      = 0U;
    uint8_t reset_cmd    = BME280_SOFT_RESET_CMD; // 0xB6 gia reset
    uint8_t sleep_meas   = 0x00U;                 // mode = 00 (Sleep) πριν το config !!! SOS (Αλλιώς μπορεί να γίνει ignore το config)
    uint8_t hum_skip     = 0x00U;                 // osrs_h = 000
    uint8_t rb_config    = 0U;                    // Τιμή που διαβάζουμε πίσω από τον 0xF5
    uint8_t rb_ctrl_meas = 0U;                    // Τιμή που διαβάζουμε πίσω από τον 0xF4

    if ((hi2c == NULL) || (cfg == NULL))
    {
        return HAL_ERROR;
    }

    // Το HAL περιμένει τη 7-bit διεύθυνση μετατοπισμένη κατά 1 bit αριστερά
    hal_addr = (uint16_t)(cfg->i2c_addr_7bit << 1);

    // 1. Έλεγχος ταυτότητας από τον ID register (0xD0 -> αναμενόμενο 0x60)
    st = HAL_I2C_Mem_Read(hi2c, hal_addr, BME280_REG_ID,
                          I2C_MEMADD_SIZE_8BIT, &chip_id, 1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }
    if (chip_id != BME280_CHIP_ID_EXPECTED)
    {
        return HAL_ERROR;
    }

    // 2. Soft reset μέσω του RESET register (0xE0 = 0xB6) και αναμονή 2 ms
    st = HAL_I2C_Mem_Write(hi2c, hal_addr, BME280_REG_RESET,
                           I2C_MEMADD_SIZE_8BIT, &reset_cmd, 1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }
    HAL_Delay(2U);

    // 3. Παραμονή σε Sleep mode (0x00 στο 0xF4) και skip υγρασίας (0x00 στο 0xF2)
    st = HAL_I2C_Mem_Write(hi2c, hal_addr, BME280_REG_CTRL_MEAS,
                           I2C_MEMADD_SIZE_8BIT, &sleep_meas, 1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }

    st = HAL_I2C_Mem_Write(hi2c, hal_addr, BME280_REG_CTRL_HUM,
                           I2C_MEMADD_SIZE_8BIT, &hum_skip, 1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }

    // 4. Ρύθμιση του CONFIG register (0xF5: t_sb & IIR filter) και readback
    st = HAL_I2C_Mem_Write(hi2c, hal_addr, BME280_REG_CONFIG,
                           I2C_MEMADD_SIZE_8BIT, (uint8_t *)&cfg->config_val,
                           1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }

    st = HAL_I2C_Mem_Read(hi2c, hal_addr, BME280_REG_CONFIG,
                          I2C_MEMADD_SIZE_8BIT, &rb_config, 1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }
    if (rb_config != (cfg->config_val & 0xFCU))
    {
        return HAL_ERROR;
    }

    // 5. Ρύθμιση CTRL_MEAS (0xF4: press, temp, operating mode) και readback
    st = HAL_I2C_Mem_Write(hi2c, hal_addr, BME280_REG_CTRL_MEAS,
                           I2C_MEMADD_SIZE_8BIT, (uint8_t *)&cfg->ctrl_meas_val,
                           1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }

    st = HAL_I2C_Mem_Read(hi2c, hal_addr, BME280_REG_CTRL_MEAS,
                          I2C_MEMADD_SIZE_8BIT, &rb_ctrl_meas, 1U, cfg->timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }
    if (rb_ctrl_meas != cfg->ctrl_meas_val)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef BME280_ReadCalib_DMA(I2C_HandleTypeDef *hi2c, uint8_t addr_7bit,
                                   uint32_t timeout_ms, BME280_Calib_t *cal)
{
    HAL_StatusTypeDef st;
    uint16_t hal_addr;
    uint8_t buf[BME280_CALIB_TP_LEN] = {0U};

    if ((hi2c == NULL) || (cal == NULL))
    {
        return HAL_ERROR;
    }

    hal_addr = (uint16_t)(addr_7bit << 1);

    /* Burst read 24 bytes από 0x88 έως 0x9F */
    st = HAL_I2C_Mem_Read(hi2c, hal_addr, BME280_REG_CALIB_00,
                          I2C_MEMADD_SIZE_8BIT, buf, BME280_CALIB_TP_LEN, timeout_ms);
    if (st != HAL_OK)
    {
        return st;
    }

    /* Temperature trimming parameters (little-endian) */
    cal->dig_T1 = (uint16_t)(((uint16_t)buf[1] << 8) | (uint16_t)buf[0]);
    cal->dig_T2 = (int16_t)(((uint16_t)buf[3] << 8)  | (uint16_t)buf[2]);
    cal->dig_T3 = (int16_t)(((uint16_t)buf[5] << 8)  | (uint16_t)buf[4]);

    /* Pressure trimming parameters (little-endian) */
    cal->dig_P1 = (uint16_t)(((uint16_t)buf[7] << 8)  | (uint16_t)buf[6]);
    cal->dig_P2 = (int16_t)(((uint16_t)buf[9] << 8)  | (uint16_t)buf[8]);
    cal->dig_P3 = (int16_t)(((uint16_t)buf[11] << 8) | (uint16_t)buf[10]);
    cal->dig_P4 = (int16_t)(((uint16_t)buf[13] << 8) | (uint16_t)buf[12]);
    cal->dig_P5 = (int16_t)(((uint16_t)buf[15] << 8) | (uint16_t)buf[14]);
    cal->dig_P6 = (int16_t)(((uint16_t)buf[17] << 8) | (uint16_t)buf[16]);
    cal->dig_P7 = (int16_t)(((uint16_t)buf[19] << 8) | (uint16_t)buf[18]);
    cal->dig_P8 = (int16_t)(((uint16_t)buf[21] << 8) | (uint16_t)buf[20]);
    cal->dig_P9 = (int16_t)(((uint16_t)buf[23] << 8) | (uint16_t)buf[22]);
    cal->t_fine = 0;

    return HAL_OK;
}

HAL_StatusTypeDef BME280_GetSensors_DMA(I2C_HandleTypeDef *hi2c, BME280_Data *data)
{
    HAL_StatusTypeDef st;
    uint16_t hal_addr;

    if ((hi2c == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }
    if (s_dma_state == BME280_DMA_BUSY)
    {
        return HAL_BUSY;
    }

    hal_addr = (uint16_t)(data->i2c_addr_7bit << 1);
    s_active_hi2c  = hi2c;
    s_active_data = data;
    s_dma_state   = BME280_DMA_BUSY;

    /* Ένα burst read 6 bytes με DMA ξεκινώντας από 0xF7 έως 0xFC */
    st = HAL_I2C_Mem_Read_DMA(hi2c, hal_addr, BME280_REG_PRESS_MSB,
                              I2C_MEMADD_SIZE_8BIT, s_rx_buf, 6U);
    if (st != HAL_OK)
    {
        s_dma_state   = BME280_DMA_ERROR;
        s_active_hi2c  = NULL;
        s_active_data = NULL;
        return st;
    }

    return HAL_OK;
}

double BME280_GetTemp_C_DMA(int32_t raw_temp_20bit, BME280_Calib_t *cal)
{
    int32_t var1;
    int32_t var2;
    int32_t t_fine_local;
    int32_t t_01c;

    if (cal == NULL)
    {
        return 0.0;
    }

    /* Υπολογισμός ενδιάμεσων όρων θερμοκρασίας (Bosch datasheet) */
    var1 = ((((raw_temp_20bit >> 3) - ((int32_t)cal->dig_T1 << 1))) *
            ((int32_t)cal->dig_T2)) >> 11;

    var2 = (((((raw_temp_20bit >> 4) - ((int32_t)cal->dig_T1)) *
             ((raw_temp_20bit >> 4) - ((int32_t)cal->dig_T1))) >> 12) *
            ((int32_t)cal->dig_T3)) >> 14;

    t_fine_local = var1 + var2;
    cal->t_fine  = t_fine_local;

    /* Μετατροπή σε 0.01 °C και έπειτα ακριβώς σε °C */
    t_01c = (t_fine_local * 5 + 128) >> 8;
    return ((double)t_01c) / 100.0;
}

double BME280_GetPress_Pa_DMA(int32_t raw_press_20bit, const BME280_Calib_t *cal)
{
    int64_t var1;
    int64_t var2;
    int64_t p_q24_8;

    if (cal == NULL)
    {
        return 0.0;
    }

    /* Χρήση 64-bit ακέραιων (int64_t) για αποφυγή υπερχείλισης */
    var1 = ((int64_t)cal->t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)cal->dig_P6;
    var2 = var2 + ((var1 * (int64_t)cal->dig_P5) << 17);
    var2 = var2 + (((int64_t)cal->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)cal->dig_P3) >> 8) +
           ((var1 * (int64_t)cal->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)cal->dig_P1) >> 33;

    if (var1 == 0)
    {
        return 0.0;
    }

    p_q24_8 = 1048576 - (int64_t)raw_press_20bit;
    p_q24_8 = (((p_q24_8 << 31) - var2) * 3125) / var1;

    var1 = (((int64_t)cal->dig_P9) * (p_q24_8 >> 13) * (p_q24_8 >> 13)) >> 25;
    var2 = (((int64_t)cal->dig_P8) * p_q24_8) >> 19;

    p_q24_8 = ((p_q24_8 + var1 + var2) >> 8) + (((int64_t)cal->dig_P7) << 4);

    /* Το p_q24_8 είναι σε Pa * 256 -> διαίρεση με 256.0 επιστρέφει απευθείας Pa */
    return ((double)p_q24_8) / 256.0;
}

void BME280_onMemRxCplt(I2C_HandleTypeDef *hi2c)
{
    if ((hi2c == NULL) || (hi2c != s_active_hi2c))
    {
        return;
    }

    if ((s_dma_state == BME280_DMA_BUSY) && (s_active_data != NULL))
    {
        // Πίεση 20-bit (0xF7..0xF9 -> s_rx_buf[0..2])
        s_active_data->raw_press = (((uint32_t)s_rx_buf[0] << 12) |
                                    ((uint32_t)s_rx_buf[1] << 4)  |
                                    ((uint32_t)s_rx_buf[2] >> 4)) & 0x000FFFFFU;

        // Θερμοκρασία 20-bit (0xFA..0xFC -> s_rx_buf[3..5])
        s_active_data->raw_temp  = (((uint32_t)s_rx_buf[3] << 12) |
                                    ((uint32_t)s_rx_buf[4] << 4)  |
                                    ((uint32_t)s_rx_buf[5] >> 4)) & 0x000FFFFFU;

        s_dma_state = BME280_DMA_DONE;
    }

    s_active_hi2c  = NULL;
    s_active_data = NULL;
}

void BME280_onError(I2C_HandleTypeDef *hi2c)
{
    if ((hi2c == NULL) || (hi2c != s_active_hi2c))
    {
        return;
    }

    if (s_dma_state == BME280_DMA_BUSY)
    {
        s_dma_state = BME280_DMA_ERROR;
    }

    s_active_hi2c  = NULL;
    s_active_data = NULL;
}
