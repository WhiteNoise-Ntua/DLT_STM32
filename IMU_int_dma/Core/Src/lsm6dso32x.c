#include "lsm6dso32x.h"
#include <string.h>

#define REG_WHO_AM_I   0x0F
#define REG_CTRL1_XL   0x10
#define REG_CTRL2_G    0x11
#define REG_CTRL3_C    0x12
#define REG_CTRL4_C    0x13
#define REG_CTRL9_XL   0x18
#define REG_OUT_TEMP_L 0x20
#define REG_OUTX_L_G   0x22
#define WHO_AM_I_VALUE 0x6C

#define DATA_LEN       14U      /* temp + gyro + accel */
#define TIMEOUT_MS     10U
#define CAL_SAMPLES    200
#define CAL_MAX_SPREAD 5.0f     /* dps, πάνω από αυτό θεωρείται ότι κουνήθηκε */

#define ACC_SCALE      0.000122f   /* g/LSB στα ±4 g */
#define GYRO_SCALE     0.070f      /* dps/LSB στα ±2000 dps */

/* Buffers για DMA: εκτός DTCM, ευθυγραμμισμένοι στα 32 bytes για το D-Cache */
static uint8_t s_tx[32] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_rx[32] __attribute__((section(".dma_buffer"), aligned(32)));

static SPI_HandleTypeDef *s_hspi;
static volatile IMU_State_t s_state = IMU_IDLE;
static uint8_t s_use_dma;
static uint32_t s_start;
static float s_gyro_offset[3];

static void cs(GPIO_PinState level)
{
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, level);
}

static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg, val };
    cs(GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(s_hspi, tx, 2, TIMEOUT_MS);
    cs(GPIO_PIN_SET);
    return st;
}

static HAL_StatusTypeDef read_regs(uint8_t reg, uint8_t *data, uint16_t len)
{
    uint8_t tx[DATA_LEN + 1U] = { 0 }, rx[DATA_LEN + 1U] = { 0 };
    if (len > DATA_LEN) return HAL_ERROR;
    tx[0] = reg | 0x80;
    cs(GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(s_hspi, tx, rx, len + 1U, TIMEOUT_MS);
    cs(GPIO_PIN_SET);
    if (st == HAL_OK) memcpy(data, &rx[1], len);
    return st;
}

/* Εγγραφή και επιβεβαίωση */
static HAL_StatusTypeDef write_check(uint8_t reg, uint8_t val)
{
    uint8_t back = 0;
    if (write_reg(reg, val) != HAL_OK) return HAL_ERROR;
    if (read_regs(reg, &back, 1) != HAL_OK) return HAL_ERROR;
    return (back == val) ? HAL_OK : HAL_ERROR;
}

static int16_t to_i16(const uint8_t *p)   /* πρώτα το χαμηλό byte */
{
    return (int16_t)(p[0] | ((uint16_t)p[1] << 8));
}

HAL_StatusTypeDef LSM6DSO32X_Init(SPI_HandleTypeDef *hspi)
{
    uint8_t v = 0;
    s_hspi = hspi;
    s_state = IMU_IDLE;
    cs(GPIO_PIN_SET);
    HAL_Delay(50);

    if (read_regs(REG_WHO_AM_I, &v, 1) != HAL_OK || v != WHO_AM_I_VALUE) return HAL_ERROR;

    if (write_reg(REG_CTRL3_C, 0x01) != HAL_OK) return HAL_ERROR;   /* reset */
    HAL_Delay(10);
    if (read_regs(REG_CTRL3_C, &v, 1) != HAL_OK || (v & 0x01)) return HAL_ERROR;

    if (write_check(REG_CTRL3_C, 0x44) != HAL_OK) return HAL_ERROR; /* BDU, auto-increment */
    if (write_check(REG_CTRL4_C, 0x04) != HAL_OK) return HAL_ERROR; /* I2C off */
    if (read_regs(REG_CTRL9_XL, &v, 1) != HAL_OK) return HAL_ERROR;
    if (write_check(REG_CTRL9_XL, v | 0x02) != HAL_OK) return HAL_ERROR; /* I3C off */
    if (write_check(REG_CTRL1_XL, 0x40) != HAL_OK) return HAL_ERROR; /* 104 Hz, ±4 g */
    if (write_check(REG_CTRL2_G, 0x4C) != HAL_OK) return HAL_ERROR;  /* 104 Hz, ±2000 dps */
    HAL_Delay(100);
    return HAL_OK;
}

HAL_StatusTypeDef LSM6DSO32X_Calibrate(void)
{
    uint8_t b[6];
    float sum[3] = { 0 }, lo[3], hi[3];

    if (s_hspi == NULL) return HAL_ERROR;
    if (s_state == IMU_BUSY) return HAL_BUSY;

    for (int n = 0; n < CAL_SAMPLES; n++) {
        HAL_Delay(10);
        if (read_regs(REG_OUTX_L_G, b, 6) != HAL_OK) return HAL_ERROR;
        for (int i = 0; i < 3; i++) {
            float w = to_i16(&b[2 * i]) * GYRO_SCALE;
            sum[i] += w;
            if (n == 0 || w < lo[i]) lo[i] = w;
            if (n == 0 || w > hi[i]) hi[i] = w;
        }
    }
    for (int i = 0; i < 3; i++)
        if (hi[i] - lo[i] > CAL_MAX_SPREAD) return HAL_ERROR;
    for (int i = 0; i < 3; i++)
        s_gyro_offset[i] = sum[i] / CAL_SAMPLES;
    return HAL_OK;
}

static HAL_StatusTypeDef start_read(uint8_t use_dma)
{
    if (s_hspi == NULL) return HAL_ERROR;
    if (s_state == IMU_BUSY) {
        if (HAL_GetTick() - s_start < TIMEOUT_MS) return HAL_BUSY;
        s_state = IMU_ERROR;              /* κόλλησε: ακύρωση */
        HAL_SPI_Abort(s_hspi);
        cs(GPIO_PIN_SET);
    }

    memset(s_tx, 0, sizeof s_tx);
    s_tx[0] = REG_OUT_TEMP_L | 0x80;
    s_use_dma = use_dma;
    s_start = HAL_GetTick();
    s_state = IMU_BUSY;
    cs(GPIO_PIN_RESET);

    HAL_StatusTypeDef st;
    if (use_dma) {
        SCB_CleanDCache_by_Addr((uint32_t *)s_tx, sizeof s_tx);
        SCB_InvalidateDCache_by_Addr((uint32_t *)s_rx, sizeof s_rx);
        st = HAL_SPI_TransmitReceive_DMA(s_hspi, s_tx, s_rx, DATA_LEN + 1U);
    } else {
        st = HAL_SPI_TransmitReceive_IT(s_hspi, s_tx, s_rx, DATA_LEN + 1U);
    }

    if (st != HAL_OK) {
        cs(GPIO_PIN_SET);
        s_state = IMU_ERROR;
    }
    return st;
}

HAL_StatusTypeDef LSM6DSO32X_Read_IT(void)  { return start_read(0); }
HAL_StatusTypeDef LSM6DSO32X_Read_DMA(void) { return start_read(1); }

void LSM6DSO32X_OnTxRxCplt(SPI_HandleTypeDef *hspi)
{
    if (hspi != s_hspi || s_state != IMU_BUSY) return;
    cs(GPIO_PIN_SET);
    if (s_use_dma) SCB_InvalidateDCache_by_Addr((uint32_t *)s_rx, sizeof s_rx);
    s_state = IMU_DONE;
}

void LSM6DSO32X_OnError(SPI_HandleTypeDef *hspi)
{
    if (hspi != s_hspi || s_state != IMU_BUSY) return;
    cs(GPIO_PIN_SET);
    s_state = IMU_ERROR;
}

IMU_State_t LSM6DSO32X_GetState(void) { return s_state; }

uint8_t LSM6DSO32X_GetData(IMU_Data_t *out)
{
    if (s_state != IMU_DONE) return 0;

    /* όλα 0x00 ή όλα 0xFF: ο αισθητήρας δεν απάντησε */
    uint8_t all_and = 0xFF, all_or = 0x00;
    for (uint32_t i = 1; i <= DATA_LEN; i++) { all_and &= s_rx[i]; all_or |= s_rx[i]; }
    if (all_and == 0xFF || all_or == 0x00) { s_state = IMU_ERROR; return 0; }

    out->temp_c = to_i16(&s_rx[1]) / 256.0f + 25.0f;
    for (int i = 0; i < 3; i++) {
        out->gyro_dps[i] = to_i16(&s_rx[3 + 2 * i]) * GYRO_SCALE - s_gyro_offset[i];
        out->accel_g[i]  = to_i16(&s_rx[9 + 2 * i]) * ACC_SCALE;
    }
    s_state = IMU_IDLE;
    return 1;
}
