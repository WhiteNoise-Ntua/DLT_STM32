/*
 * ICM40609D_dma.cpp
 *
 *  Created on: Dec 24, 2026
 *      Author: ZARO
 */

#include "ICM40609D_dma.h"

static volatile ICM40609D_DMA_State_t s_dma_state = ICM40609D_DMA_IDLE; //τρεχουσα κατασταση μεταφορας DMA
static ICM40609D_Data_t *s_active_data = NULL; //δεικτης στο struct εξοδου για την ενεργη μεταφορα
static SPI_HandleTypeDef *s_active_hspi = NULL; // Δείκτης στο SPI handle της ενεργής μεταφοράς DMA
static uint8_t s_tx_buf[ICM40609D_SENSOR_DATA_LEN + 1U] = {0U}; // Bytes που στέλνουμε: διεύθυνση + 14 κενά
static uint8_t s_rx_buf[ICM40609D_SENSOR_DATA_LEN + 1U] = {0U}; // Bytes που λαμβάνουμε: 1 άχρηστο + 14 μετρήσεων
static uint32_t s_start_tick = 0U; // Πότε ξεκίνησε η ενεργή μεταφορά, σε ms

ICM40609D_DMA_State_t ICM40609D_GetDMAState(void)
{
    return s_dma_state;
}

void ICM40609D_ClearDMAState(void)
{
    // Όσο υπάρχει μεταφορά σε εξέλιξη, η κατάσταση δεν μηδενίζεται
    if (s_dma_state != ICM40609D_DMA_BUSY)
    {
        s_dma_state = ICM40609D_DMA_IDLE;
    }
}

// Εγγραφή ενός καταχωρητή με polling
static HAL_StatusTypeDef ICM40609D_WriteReg(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg,
                                            uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef st;
    uint8_t tx[2] = {reg, value};   // Διεύθυνση (bit 7 = 0 για εγγραφή) και τιμή

    HAL_GPIO_WritePin(cfg->cs_port, cfg->cs_pin, GPIO_PIN_RESET);   // CS low: αρχή επικοινωνίας
    st = HAL_SPI_Transmit(hspi, tx, 2U, cfg->timeout_ms);
    HAL_GPIO_WritePin(cfg->cs_port, cfg->cs_pin, GPIO_PIN_SET);     // CS high: τέλος, ακόμα και σε σφάλμα

    return st;
}

// Ανάγνωση ενός ή περισσότερων συνεχόμενων καταχωρητών με polling (έως 14 bytes)
static HAL_StatusTypeDef ICM40609D_ReadRegs(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg,
                                            uint8_t reg, uint8_t *data, uint8_t len)
{
    HAL_StatusTypeDef st;
    uint8_t tx[ICM40609D_SENSOR_DATA_LEN + 1U] = {0U};
    uint8_t rx[ICM40609D_SENSOR_DATA_LEN + 1U] = {0U};

    if ((len == 0U) || (len > ICM40609D_SENSOR_DATA_LEN))
    {
        return HAL_ERROR;
    }

    tx[0] = reg | ICM40609D_SPI_READ_BIT;   // Διεύθυνση με bit 7 = 1 για ανάγνωση

    HAL_GPIO_WritePin(cfg->cs_port, cfg->cs_pin, GPIO_PIN_RESET);   // CS low: αρχή επικοινωνίας
    st = HAL_SPI_TransmitReceive(hspi, tx, rx, (uint16_t)(len + 1U), cfg->timeout_ms);
    HAL_GPIO_WritePin(cfg->cs_port, cfg->cs_pin, GPIO_PIN_SET);     // CS high: τέλος, ακόμα και σε σφάλμα

    if (st != HAL_OK)
    {
        return st;
    }

    // Το rx[0] είναι άχρηστο, τα δεδομένα ξεκινούν από το rx[1]
    for (uint8_t i = 0U; i < len; i++)
    {
        data[i] = rx[i + 1U];
    }

    return HAL_OK;
}

// Εγγραφή ενός καταχωρητή και επιβεβαίωση με ανάγνωση της τιμής του
static HAL_StatusTypeDef ICM40609D_WriteRegCheck(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg,
                                                 uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef st;
    uint8_t readback = 0U;

    st = ICM40609D_WriteReg(hspi, cfg, reg, value);
    if (st != HAL_OK)
    {
        return st;
    }

    st = ICM40609D_ReadRegs(hspi, cfg, reg, &readback, 1U);
    if (st != HAL_OK)
    {
        return st;
    }

    return (readback == value) ? HAL_OK : HAL_ERROR;
}

// Αρχικοποίηση αισθητήρα με polling, καλείται μία φορά στην εκκίνηση
HAL_StatusTypeDef ICM40609D_Init_DMA(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg)
{
    HAL_StatusTypeDef st;
    uint8_t val = 0U;

    if ((hspi == NULL) || (cfg == NULL) || (cfg->cs_port == NULL))
    {
        return HAL_ERROR;
    }

    // Accel και gyro πρέπει να έχουν το ίδιο ODR (bits 3:0), αλλιώς ο πιο αργός δίνει άκυρες μετρήσεις
    if ((cfg->gyro_config0_val & 0x0FU) != (cfg->accel_config0_val & 0x0FU))
    {
        return HAL_ERROR;
    }

    // 1. CS high (αισθητήρας μη επιλεγμένος) και αναμονή μετά την τροφοδοσία
    HAL_GPIO_WritePin(cfg->cs_port, cfg->cs_pin, GPIO_PIN_SET);
    HAL_Delay(ICM40609D_POWER_ON_DELAY_MS);

    // 2. Επιλογή bank 0, εκεί βρίσκονται οι καταχωρητές που χρησιμοποιούμε
    st = ICM40609D_WriteReg(hspi, cfg, ICM40609D_REG_BANK_SEL, ICM40609D_BANK_0);
    if (st != HAL_OK)
    {
        return st;
    }

    // 3. Έλεγχος ταυτότητας
    st = ICM40609D_ReadRegs(hspi, cfg, ICM40609D_REG_WHO_AM_I, &val, 1U);
    if (st != HAL_OK)
    {
        return st;
    }
    if (val != ICM40609D_WHO_AM_I_EXPECTED)
    {
        return HAL_ERROR;
    }

    // 4. Ανάγνωση του INT_STATUS, ώστε να μηδενιστεί τυχόν παλιά σημαία reset
    st = ICM40609D_ReadRegs(hspi, cfg, ICM40609D_REG_INT_STATUS, &val, 1U);
    if (st != HAL_OK)
    {
        return st;
    }

    // 5. Soft reset: όλοι οι καταχωρητές επιστρέφουν στις αρχικές τιμές τους
    st = ICM40609D_WriteReg(hspi, cfg, ICM40609D_REG_DEVICE_CONFIG, ICM40609D_SOFT_RESET_CMD);
    if (st != HAL_OK)
    {
        return st;
    }
    HAL_Delay(ICM40609D_RESET_DELAY_MS);   // Καμία πρόσβαση στον αισθητήρα μέχρι να ολοκληρωθεί

    // 6. Επιβεβαίωση ότι το reset ολοκληρώθηκε
    st = ICM40609D_ReadRegs(hspi, cfg, ICM40609D_REG_INT_STATUS, &val, 1U);
    if (st != HAL_OK)
    {
        return st;
    }
    if ((val & ICM40609D_INT_RESET_DONE) == 0U)
    {
        return HAL_ERROR;
    }

    // 7. Ταχύτητα ακμών των εξόδων για SPI
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_DRIVE_CONFIG, ICM40609D_DRIVE_CONFIG_SPI);
    if (st != HAL_OK)
    {
        return st;
    }

    // 8. Μετρήσεις σε big-endian, απενεργοποίηση του I2C
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_INTF_CONFIG0, ICM40609D_INTF_CONFIG0_SPI);
    if (st != HAL_OK)
    {
        return st;
    }

    // 9. Κανονική λειτουργία (όχι test mode) και ρολόι από PLL όταν είναι διαθέσιμο
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_INTF_CONFIG1, ICM40609D_INTF_CONFIG1_NORMAL);
    if (st != HAL_OK)
    {
        return st;
    }

    // 10. Accel και gyro κλειστά, απαραίτητο πριν από την αλλαγή των φίλτρων
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_PWR_MGMT0, ICM40609D_PWR_ALL_OFF);
    if (st != HAL_OK)
    {
        return st;
    }

    // 11. Κλίμακα και ρυθμός δειγμάτων του gyro
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_GYRO_CONFIG0, cfg->gyro_config0_val);
    if (st != HAL_OK)
    {
        return st;
    }

    // 12. Κλίμακα και ρυθμός δειγμάτων του accel
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_ACCEL_CONFIG0, cfg->accel_config0_val);
    if (st != HAL_OK)
    {
        return st;
    }

    // 13. Φίλτρο θερμοκρασίας και τάξη φίλτρου του gyro
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_GYRO_CONFIG1, cfg->gyro_config1_val);
    if (st != HAL_OK)
    {
        return st;
    }

    // 14. Εύρος ζώνης των φίλτρων accel και gyro
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_GYRO_ACCEL_CONFIG0, cfg->gyro_accel_config0_val);
    if (st != HAL_OK)
    {
        return st;
    }

    // 15. Τάξη φίλτρου του accel
    st = ICM40609D_WriteRegCheck(hspi, cfg, ICM40609D_REG_ACCEL_CONFIG1, cfg->accel_config1_val);
    if (st != HAL_OK)
    {
        return st;
    }

    // 16. Ενεργοποίηση accel και gyro σε Low Noise mode
    st = ICM40609D_WriteReg(hspi, cfg, ICM40609D_REG_PWR_MGMT0, ICM40609D_PWR_ACCEL_LN | ICM40609D_PWR_GYRO_LN);
    if (st != HAL_OK)
    {
        return st;
    }
    HAL_Delay(ICM40609D_MODE_DELAY_MS);         // Καμία εγγραφή αμέσως μετά την ενεργοποίηση

    // 17. Επιβεβαίωση ότι ενεργοποιήθηκαν και οι δύο
    st = ICM40609D_ReadRegs(hspi, cfg, ICM40609D_REG_PWR_MGMT0, &val, 1U);
    if (st != HAL_OK)
    {
        return st;
    }
    if (val != (ICM40609D_PWR_ACCEL_LN | ICM40609D_PWR_GYRO_LN))
    {
        return HAL_ERROR;
    }

    // 18. Αναμονή μέχρι να σταθεροποιηθεί το gyro
    HAL_Delay(ICM40609D_GYRO_START_DELAY_MS);

    return HAL_OK;
}

// Ένωση δύο bytes (πρώτα το μεγάλο) σε έναν προσημασμένο αριθμό 16 bit
static int16_t ICM40609D_ToInt16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)(((uint16_t)msb << 8) | lsb);
}

// Ευαισθησία του gyro σε LSB/(deg/s), από την κλίμακα που ορίζει ο GYRO_CONFIG0
static float ICM40609D_GyroSensitivity(uint8_t gyro_config0_val)
{
    switch (gyro_config0_val & 0xE0U)   // Κρατάμε μόνο τα bits 7:5 (κλίμακα)
    {
        case ICM40609D_GYRO_FS_1000DPS:   return ICM40609D_GYRO_SENS_1000DPS;
        case ICM40609D_GYRO_FS_500DPS:    return ICM40609D_GYRO_SENS_500DPS;
        case ICM40609D_GYRO_FS_250DPS:    return ICM40609D_GYRO_SENS_250DPS;
        case ICM40609D_GYRO_FS_125DPS:    return ICM40609D_GYRO_SENS_125DPS;
        case ICM40609D_GYRO_FS_62_5DPS:   return ICM40609D_GYRO_SENS_62_5DPS;
        case ICM40609D_GYRO_FS_31_25DPS:  return ICM40609D_GYRO_SENS_31_25DPS;
        case ICM40609D_GYRO_FS_15_625DPS: return ICM40609D_GYRO_SENS_15_625DPS;
        default:                          return ICM40609D_GYRO_SENS_2000DPS;   // Bits 7:5 = 000
    }
}

// Ευαισθησία του accel σε LSB/g, από την κλίμακα που ορίζει ο ACCEL_CONFIG0
static float ICM40609D_AccelSensitivity(uint8_t accel_config0_val)
{
    switch (accel_config0_val & 0xE0U)   // Κρατάμε μόνο τα bits 7:5 (κλίμακα)
    {
        case ICM40609D_ACCEL_FS_16G: return ICM40609D_ACCEL_SENS_16G;
        case ICM40609D_ACCEL_FS_8G:  return ICM40609D_ACCEL_SENS_8G;
        case ICM40609D_ACCEL_FS_4G:  return ICM40609D_ACCEL_SENS_4G;
        default:                     return ICM40609D_ACCEL_SENS_32G;   // Bits 7:5 = 000
    }
}

// Μέτρηση του offset του gyro (ΘΑ ΔΟΥΜΕ ΓΙΑ accel) με polling, μία φορά μετά το init και με τον αισθητήρα ακίνητο
HAL_StatusTypeDef ICM40609D_Calibrate_DMA(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg, ICM40609D_Calib_t *cal)
{
    float sens;
    HAL_StatusTypeDef st;
    uint8_t  buf[6];                // Gyro X, Y, Z, από 2 bytes
    int16_t  raw[3];                // Τρέχον δείγμα X, Y, Z
    int32_t  sum[3] = {0, 0, 0};    // Άθροισμα κάθε άξονα
    uint32_t valid = 0U;            // Πλήθος έγκυρων δειγμάτων
    int16_t  min[3] = {INT16_MAX, INT16_MAX, INT16_MAX};    // Μικρότερη τιμή κάθε άξονα
    int16_t  max[3] = {INT16_MIN, INT16_MIN, INT16_MIN};    // Μεγαλύτερη τιμή κάθε άξονα
    float    offset[3];             // Offset κάθε άξονα σε deg/s

    if ((hspi == NULL) || (cfg == NULL) || (cfg->cs_port == NULL) || (cal == NULL))
    {
        return HAL_ERROR;
    }

    // Δεν ξεκινάμε όσο υπάρχει ανάγνωση με dma σε εξέλιξη
    if (s_dma_state == ICM40609D_DMA_BUSY)
    {
        return HAL_BUSY;
    }

    // 1. Ευαισθησία για την κλίμακα που ορίστηκε στο init
    sens = ICM40609D_GyroSensitivity(cfg->gyro_config0_val);

    // 2. Συλλογή δειγμάτων
    for (uint32_t i = 0U; i < ICM40609D_CAL_SAMPLES; i++)
    {
        HAL_Delay(ICM40609D_CAL_SAMPLE_DELAY_MS);

        st = ICM40609D_ReadRegs(hspi, cfg, ICM40609D_REG_GYRO_DATA_X1, buf, 6U);
        if (st != HAL_OK)
        {
            return st;
        }

        raw[0] = ICM40609D_ToInt16(buf[0], buf[1]);
        raw[1] = ICM40609D_ToInt16(buf[2], buf[3]);
        raw[2] = ICM40609D_ToInt16(buf[4], buf[5]);

        // Τα άκυρα δείγματα δεν μετράνε στον μέσο όρο
        if ((raw[0] == ICM40609D_INVALID_SAMPLE) || (raw[1] == ICM40609D_INVALID_SAMPLE) ||
            (raw[2] == ICM40609D_INVALID_SAMPLE))
        {
            continue;
        }

        sum[0] += raw[0];
        sum[1] += raw[1];
        sum[2] += raw[2];
        valid++;

        // Ενημέρωση μικρότερης και μεγαλύτερης τιμής
        for (uint32_t axis = 0U; axis < 3U; axis++)
        {
            if (raw[axis] < min[axis])
            {
                min[axis] = raw[axis];
            }
            if (raw[axis] > max[axis])
            {
                max[axis] = raw[axis];
            }
        }
    }

    if (valid < ICM40609D_CAL_MIN_VALID)
    {
        return HAL_ERROR;
    }

    // Αν κανένας άξονας δεν άλλαξε καθόλου, ο αισθητήρας δεν στέλνει πραγματικές μετρήσεις
    if ((max[0] == min[0]) && (max[1] == min[1]) && (max[2] == min[2]))
    {
        return HAL_ERROR;
    }

    // 3. Έλεγχος ακινησίας: μεγάλη διακύμανση σημαίνει ότι ο αισθητήρας κουνήθηκε
    for (uint32_t axis = 0U; axis < 3U; axis++)
    {
        float spread_dps = (float)(max[axis] - min[axis]) / sens;

        if (spread_dps > ICM40609D_CAL_MAX_SPREAD_DPS)
        {
            return HAL_ERROR;
        }
    }

    // 4. Μέσος όρος σε deg/s και έλεγχος ότι έχει λογική τιμή
    for (uint32_t axis = 0U; axis < 3U; axis++)
    {
        offset[axis] = ((float)sum[axis] / (float)valid) / sens;

        if ((offset[axis] > ICM40609D_CAL_MAX_OFFSET_DPS) || (offset[axis] < -ICM40609D_CAL_MAX_OFFSET_DPS))
        {
            return HAL_ERROR;
        }
    }

    // 5. Αποθήκευση μόνο αφού πέρασαν όλοι οι έλεγχοι, τα πεδία του accel δεν αλλάζουν
    cal->gyro_offset_x_dps = offset[0];
    cal->gyro_offset_y_dps = offset[1];
    cal->gyro_offset_z_dps = offset[2];

    return HAL_OK;
}

// Ξεκινά μία ανάγνωση όλων των μετρήσεων με dma και επιστρέφει αμέσως
HAL_StatusTypeDef ICM40609D_GetSensors_DMA(SPI_HandleTypeDef *hspi, ICM40609D_Data_t *data)
{
    HAL_StatusTypeDef st;

    if ((hspi == NULL) || (data == NULL) || (data->cs_port == NULL) ||
        (hspi->hdmatx == NULL) || (hspi->hdmarx == NULL))
    {
        return HAL_ERROR;
    }

    // Μία ανάγνωση τη φορά
    if (s_dma_state == ICM40609D_DMA_BUSY)
    {
        if ((HAL_GetTick() - s_start_tick) < ICM40609D_DMA_TIMEOUT_MS)
        {
            return HAL_BUSY;
        }

        // Η προηγούμενη μεταφορά κόλλησε: την ακυρώνουμε και συνεχίζουμε με καινούργια
        s_dma_state = ICM40609D_DMA_ERROR;   // Πρώτα αυτό, ώστε ένα καθυστερημένο callback να αγνοηθεί
        (void)HAL_SPI_Abort(s_active_hspi);
        HAL_GPIO_WritePin(s_active_data->cs_port, s_active_data->cs_pin, GPIO_PIN_SET);
    }

    // 1. Τα χρειάζεται το callback, για να ξέρει πού θα αποθηκεύσει τις μετρήσεις
    s_active_data = data;
    s_active_hspi = hspi;

    // 2. Διεύθυνση του πρώτου καταχωρητή με bit 7 = 1 για ανάγνωση, τα υπόλοιπα bytes μένουν 0
    s_tx_buf[0] = ICM40609D_REG_TEMP_DATA1 | ICM40609D_SPI_READ_BIT;

    // 3. BUSY πριν από την εκκίνηση, γιατί το interrupt μπορεί να έρθει αμέσως
    s_start_tick = HAL_GetTick();
    s_dma_state = ICM40609D_DMA_BUSY;

    // 4. CS low και εκκίνηση, το CS θα γίνει high στο callback (Datasheet λεει οτι υποστηριζει burst read, αλλα auto-increment λεει ρητα για I2C, οποτε να το ελεγξουμε)
    HAL_GPIO_WritePin(data->cs_port, data->cs_pin, GPIO_PIN_RESET);
    st = HAL_SPI_TransmitReceive_DMA(hspi, s_tx_buf, s_rx_buf, ICM40609D_SENSOR_DATA_LEN + 1U);
    if (st != HAL_OK)
    {
        // Η μεταφορά δεν ξεκίνησε, άρα δεν θα έρθει callback
        HAL_GPIO_WritePin(data->cs_port, data->cs_pin, GPIO_PIN_SET);
        s_dma_state = ICM40609D_DMA_ERROR;

        // Αν ένα κανάλι DMA έμεινε απασχολημένο από παλιό σφάλμα, το ελευθερώνουμε για την επόμενη ανάγνωση
        if (st == HAL_ERROR)
        {
            (void)HAL_DMA_Abort(hspi->hdmarx);
            (void)HAL_DMA_Abort(hspi->hdmatx);
        }

        return st;
    }

    return HAL_OK;
}

// Καλείται από το HAL_SPI_TxRxCpltCallback, όταν ολοκληρωθεί η μεταφορά
void ICM40609D_onTxRxCplt_DMA(SPI_HandleTypeDef *hspi)
{
    bool all_low  = true;   // Όλα τα bytes είναι 0x00
    bool all_high = true;   // Όλα τα bytes είναι 0xFF

    // Αγνοούμε μεταφορές που δεν ξεκίνησε αυτός ο driver
    if ((s_dma_state != ICM40609D_DMA_BUSY) || (hspi != s_active_hspi))
    {
        return;
    }

    // 1. CS high: τέλος επικοινωνίας
    HAL_GPIO_WritePin(s_active_data->cs_port, s_active_data->cs_pin, GPIO_PIN_SET);

    // 2. Αν όλα τα bytes είναι 0x00 ή όλα 0xFF, ο αισθητήρας δεν απάντησε
    for (uint32_t i = 1U; i <= ICM40609D_SENSOR_DATA_LEN; i++)
    {
        if (s_rx_buf[i] != 0x00U)
        {
            all_low = false;
        }
        if (s_rx_buf[i] != 0xFFU)
        {
            all_high = false;
        }
    }
    if (all_low || all_high)
    {
        s_dma_state = ICM40609D_DMA_ERROR;
        return;
    }

    // 3. Άκυρη μέτρηση σε οποιονδήποτε άξονα του accel ή του gyro: κρατάμε τις προηγούμενες
    for (uint32_t i = 3U; i < ICM40609D_SENSOR_DATA_LEN; i += 2U)
    {
        if (ICM40609D_ToInt16(s_rx_buf[i], s_rx_buf[i + 1U]) == ICM40609D_INVALID_SAMPLE)
        {
            s_dma_state = ICM40609D_DMA_ERROR;
            return;
        }
    }

    // 4. Αποθήκευση των μετρήσεων, το s_rx_buf[0] είναι άχρηστο
    s_active_data->raw_temp    = ICM40609D_ToInt16(s_rx_buf[1],  s_rx_buf[2]);
    s_active_data->raw_accel_x = ICM40609D_ToInt16(s_rx_buf[3],  s_rx_buf[4]);
    s_active_data->raw_accel_y = ICM40609D_ToInt16(s_rx_buf[5],  s_rx_buf[6]);
    s_active_data->raw_accel_z = ICM40609D_ToInt16(s_rx_buf[7],  s_rx_buf[8]);
    s_active_data->raw_gyro_x  = ICM40609D_ToInt16(s_rx_buf[9],  s_rx_buf[10]);
    s_active_data->raw_gyro_y  = ICM40609D_ToInt16(s_rx_buf[11], s_rx_buf[12]);
    s_active_data->raw_gyro_z  = ICM40609D_ToInt16(s_rx_buf[13], s_rx_buf[14]);

    // 5. Τελευταίο το DONE, αφού έχουν αποθηκευτεί όλα
    s_dma_state = ICM40609D_DMA_DONE;
}

// Καλείται από το HAL_SPI_ErrorCallback, όταν η μεταφορά αποτύχει
void ICM40609D_onError_DMA(SPI_HandleTypeDef *hspi)
{
    // Αγνοούμε μεταφορές που δεν ξεκίνησε αυτός ο driver
    if ((s_dma_state != ICM40609D_DMA_BUSY) || (hspi != s_active_hspi))
    {
        return;
    }

    // CS high, ώστε ο αισθητήρας να είναι έτοιμος για την επόμενη ανάγνωση
    HAL_GPIO_WritePin(s_active_data->cs_port, s_active_data->cs_pin, GPIO_PIN_SET);

    // Οι προηγούμενες μετρήσεις μένουν όπως ήταν
    s_dma_state = ICM40609D_DMA_ERROR;
}

// Επιτάχυνση ενός άξονα σε g, διορθωμένη με το offset του
float ICM40609D_GetAccel_g_DMA(int16_t raw_accel, uint8_t accel_config0_val, float offset_g)
{
    return ((float)raw_accel / ICM40609D_AccelSensitivity(accel_config0_val)) - offset_g;
}

// Γωνιακή ταχύτητα ενός άξονα σε deg/s, διορθωμένη με το offset του
float ICM40609D_GetGyro_dps_DMA(int16_t raw_gyro, uint8_t gyro_config0_val, float offset_dps)
{
    return ((float)raw_gyro / ICM40609D_GyroSensitivity(gyro_config0_val)) - offset_dps;
}

// Θερμοκρασία του αισθητήρα σε °C
float ICM40609D_GetTemp_C_DMA(int16_t raw_temp)
{
    return ((float)raw_temp / ICM40609D_TEMP_SENS) + ICM40609D_TEMP_OFFSET_C;
}



