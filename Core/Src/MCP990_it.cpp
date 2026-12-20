/*
 * MCP990_it.cpp
 *
 *  Created on: Dec 18, 2026
 *      Author: ZARO
 */
#include "MCP990_it.h"

#define CONV_RATE        0x04
#define HIGH_LIMIT_C     85
#define THERM_LIMIT_C    85


// Καταχωρητές του chip
#define REG_INT_TEMP_HIGH   0x00   // εσωτερική θερμοκρασία, ακέραιο μέρος
#define REG_EXT_TEMP_HIGH   0x01   // εξωτερική θερμοκρασία, ακέραιο μέρος
#define REG_STATUS          0x02   // bit 7 = BUSY
#define REG_CONFIG_READ     0x03   // ανάγνωση ρυθμίσεων
#define REG_CONFIG_WRITE    0x09   // εγγραφή ρυθμίσεων
#define REG_CONV_RATE_WRITE 0x0A   // ρυθμός μετρήσεων
#define REG_EXT_TEMP_LOW    0x10   // εξωτερική θερμοκρασία, δεκαδικό μέρος
#define REG_EXT_FAULT       0x1B   // σφάλματα διόδου
#define REG_INT_TEMP_LOW    0x29   // εσωτερική θερμοκρασία, δεκαδικό μέρος
#define REG_HIGH_STATUS     0x35
#define REG_LOW_STATUS      0x36
#define REG_MANUFACTURER_ID 0xFE   // πρέπει να διαβάζεται 0x5D
#define REG_ONE_SHOT        0x0F

#define REG_INT_HIGH_LIMIT  0x0B
#define REG_INT_LOW_LIMIT   0x0C
#define REG_INT_THERM_LIMIT 0x20
#define REG_EXT_HIGH_LIMIT  0x0D
#define REG_EXT_LOW_LIMIT   0x0E
#define REG_EXT_THERM_LIMIT 0x19


#define CFG_ALERT_MASK      0x80
#define CFG_STANDBY         0x40
#define CFG_EXTENDED_RANGE  0x04

static I2C_HandleTypeDef *s_i2c = NULL;
static uint16_t s_dev;

typedef enum
{
    MCP990_CH_NONE = 0,
    MCP990_CH_INTERNAL,
    MCP990_CH_EXTERNAL
} MCP990_Channel_t; //Ελεγχος για το αν διαβαζουμε internal/external channel

typedef enum
{
    MCP990_STEP_IDLE = 0,
    MCP990_STEP_READ_HIGH,
    MCP990_STEP_READ_LOW
} MCP990_ReadStep_t; //Ελεγχος για το αν διαβαζουμε high ή low --> ΠΡΕΠΕΙ ΠΡΩΤΑ HIGH ΚΑΙ ΜΕΤΑ LOW

volatile MCP990_IT_State_t s_it_state = MCP990_IT_IDLE;
static uint8_t s_high = 0;
static uint8_t s_low = 0;
static float s_last_temp = 0.0f;
static MCP990_Channel_t s_active_ch = MCP990_CH_NONE;
static MCP990_ReadStep_t s_read_step = MCP990_STEP_IDLE;

MCP990_IT_State_t MCP9902_GetITState(void)
{
	return s_it_state;
}

void MCP9902_ClearITState(void)
{
	s_it_state = MCP990_IT_IDLE;
}

int MCP9902_Init_IT(I2C_HandleTypeDef *hi2c, uint8_t addr)
{
    uint8_t data;

    s_i2c = hi2c;
    s_dev = (uint16_t)(addr << 1);

    // Το chip θέλει έως 20 ms μετά την τροφοδοσία
    HAL_Delay(20);

    // Έλεγχος ότι μιλάμε με MCP990x: ο καταχωρητής 0xFE πρέπει να δίνει 0x5D
    if (HAL_I2C_Mem_Read(s_i2c, s_dev, REG_MANUFACTURER_ID,
                         I2C_MEMADD_SIZE_8BIT, &data, 1, 100) != HAL_OK)
        return MCP_ERR_I2C;
    if (data != 0x5D)
        return MCP_ERR_ID;

    // Βάζουμε το chip σε αναμονή (standby) ώστε να αλλάξουμε ρυθμίσεις με ασφάλεια.
    data = CFG_STANDBY | CFG_ALERT_MASK | CFG_EXTENDED_RANGE;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_CONFIG_WRITE,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // Περιμένουμε να τελειώσει τυχόν μέτρηση που ήταν σε εξέλιξη
    HAL_Delay(200);

    // Ρυθμός μετρήσεων
    data = CONV_RATE;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_CONV_RATE_WRITE,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // Όρια θερμοκρασίας. Στο extended range, η τιμή που γράφουμε είναι (°C + 64)
    data = HIGH_LIMIT_C + 64;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_INT_HIGH_LIMIT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_EXT_HIGH_LIMIT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    data = THERM_LIMIT_C + 64;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_INT_THERM_LIMIT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_EXT_THERM_LIMIT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    data = 0x00;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_INT_LOW_LIMIT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_EXT_LOW_LIMIT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // Διαβάζουμε τις ρυθμίσεις για να δούμε ότι γράφτηκαν
    if (HAL_I2C_Mem_Read(s_i2c, s_dev, REG_CONFIG_READ,
                         I2C_MEMADD_SIZE_8BIT, &data, 1, 100) != HAL_OK)
        return MCP_ERR_I2C;
    if ((data & CFG_EXTENDED_RANGE) == 0)
        return MCP_ERR_I2C;

    // Ζητάμε μία μέτρηση τώρα (one-shot), ώστε οι καταχωρητές θερμοκρασίας
    data = 0x01;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_ONE_SHOT,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    HAL_Delay(10);

    // Περιμένουμε μέχρι το BUSY bit (bit 7 του STATUS) να γίνει 0
    for (int i = 0; i < 300; i++)  // έως 3 δευτερόλεπτα
    {
        HAL_I2C_Mem_Read(s_i2c, s_dev, REG_STATUS,
                         I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
        if ((data & 0x80) == 0)
            break;
        HAL_Delay(10);
    }

    // Καθαρίζουμε παλιές σημαίες συναγερμού (καθαρίζουν όταν διαβαστούν)
    HAL_I2C_Mem_Read(s_i2c, s_dev, REG_HIGH_STATUS,
                     I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    HAL_I2C_Mem_Read(s_i2c, s_dev, REG_LOW_STATUS,
                     I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    HAL_I2C_Mem_Read(s_i2c, s_dev, REG_EXT_FAULT,
                     I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // Κανονική λειτουργία: το chip μετράει συνεχώς
    data = CFG_ALERT_MASK | CFG_EXTENDED_RANGE;
    HAL_I2C_Mem_Write(s_i2c, s_dev, REG_CONFIG_WRITE,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    return MCP_OK;
}

int MCP9902_ReadInternal_IT(void)
{
	if(s_i2c == NULL)
	{
		s_it_state = MCP990_IT_ERROR;
		return MCP_ERR_I2C;
	}

	if(s_it_state == MCP990_IT_BUSY) return MCP_BUSY;

	s_active_ch = MCP990_CH_INTERNAL;
	s_read_step = MCP990_STEP_READ_HIGH;
	s_it_state = MCP990_IT_BUSY;

    // ΠΡΟΣΟΧΗ: πρώτα διαβάζουμε το "high" και μετά το "low" (το ζητάει το datasheet)
    if (HAL_I2C_Mem_Read_IT(s_i2c, s_dev, REG_INT_TEMP_HIGH,
                         I2C_MEMADD_SIZE_8BIT, &s_high, 1) != HAL_OK)
    {
    	s_active_ch = MCP990_CH_NONE;
    	s_read_step = MCP990_STEP_IDLE;
    	s_it_state = MCP990_IT_ERROR;
    	return MCP_ERR_I2C;
    }

    return MCP_OK;
}

int MCP9902_ReadExternal_IT(void)
{
	if(s_i2c == NULL)
	{
		s_it_state = MCP990_IT_ERROR;
		return MCP_ERR_I2C;
	}

	if(s_it_state == MCP990_IT_BUSY) return MCP_BUSY;

	s_active_ch = MCP990_CH_EXTERNAL;
	s_read_step = MCP990_STEP_READ_HIGH;
	s_it_state = MCP990_IT_BUSY;

	// ΠΡΟΣΟΧΗ: πρώτα διαβάζουμε το "high" και μετά το "low" (το ζητάει το datasheet)
	if (HAL_I2C_Mem_Read_IT(s_i2c, s_dev, REG_EXT_TEMP_HIGH,
	                     I2C_MEMADD_SIZE_8BIT, &s_high, 1) != HAL_OK)
	{
		s_active_ch = MCP990_CH_NONE;
	    s_read_step = MCP990_STEP_IDLE;
	    s_it_state = MCP990_IT_ERROR;
	    return MCP_ERR_I2C;
	}

	return MCP_OK;
}

void MCP9902_onMemRxCplt(I2C_HandleTypeDef *hi2c)
{
	if ((hi2c == NULL) || (hi2c != s_i2c) || (s_it_state != MCP990_IT_BUSY)) return;

	if (s_read_step == MCP990_STEP_READ_HIGH) // πρέπει να διαβάσουμε και το low
	{
		uint16_t reg = REG_INT_TEMP_LOW;
		if (s_active_ch == MCP990_CH_EXTERNAL) reg = REG_EXT_TEMP_LOW;

		s_read_step = MCP990_STEP_READ_LOW;
		if (HAL_I2C_Mem_Read_IT(s_i2c, s_dev, reg,
		                        I2C_MEMADD_SIZE_8BIT, &s_low, 1) != HAL_OK)
		{
			s_active_ch = MCP990_CH_NONE;
			s_read_step = MCP990_STEP_IDLE;
			s_it_state = MCP990_IT_ERROR;
		}
	}
	else if (s_read_step == MCP990_STEP_READ_LOW) // είμαστε έτοιμοι για υπολογισμό
	{
		int raw = ((int)s_high << 3) | (s_low >> 5);

		if ((s_active_ch == MCP990_CH_EXTERNAL) && (raw == 0))
		{
			s_it_state = MCP990_IT_ERROR;
		}
		else
		{
			s_last_temp = raw * 0.125f - 64.0f;
			s_it_state = MCP990_IT_DONE;
		}

		s_active_ch = MCP990_CH_NONE;
		s_read_step = MCP990_STEP_IDLE;
	}
}

void MCP9902_onError(I2C_HandleTypeDef *hi2c)
{
	if ((hi2c == NULL) || (hi2c != s_i2c) || (s_it_state != MCP990_IT_BUSY)) return;
	s_active_ch = MCP990_CH_NONE;
	s_read_step = MCP990_STEP_IDLE;
	s_it_state = MCP990_IT_ERROR;
}

float MCP9902_GetTemp_IT(void) // για κληση της να ελεγχεται αν η κατασταση της μεταφορας ειναι DONE
{
    return s_last_temp;
}
