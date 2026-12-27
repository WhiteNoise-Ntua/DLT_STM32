/*
 * MCP990.h
 *
 *  Created on: Dec 9, 2026
 *      Author: ChrisAn
 */

#ifndef INC_MCP990_H_
#define INC_MCP990_H_

#include "main.h"   /* φέρνει το stm32h7xx_hal.h */

/* Διεύθυνση I2C ανάλογα με την αντίσταση στο pin 4 (THERM/ADDR) προς VDD */
#define MCP9902_ADDR_4K7   0x7C
#define MCP9902_ADDR_6K8   0x5C
#define MCP9902_ADDR_10K   0x4C
#define MCP9902_ADDR_15K   0x6C
#define MCP9902_ADDR_22K   0x1C
#define MCP9902_ADDR_33K   0x3C

/* Τιμές που επιστρέφουν οι συναρτήσεις */
#define MCP_OK          0
#define MCP_ERR_I2C    -1   /* πρόβλημα επικοινωνίας I2C                */
#define MCP_ERR_ID     -2   /* το chip δεν απάντησε σαν MCP990x         */
#define MCP_ERR_DIODE  -3   /* η εξωτερική δίοδος είναι ανοιχτή/σπασμένη */

int MCP9902_Init(I2C_HandleTypeDef *hi2c, uint8_t addr);
int MCP9902_ReadInternal(float *temp);   /* θερμοκρασία του ίδιου του chip */
int MCP9902_ReadExternal(float *temp);   /* θερμοκρασία της εξωτερικής διόδου */

#endif /* INC_MCP990_H_ */
