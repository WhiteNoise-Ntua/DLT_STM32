/*
 * MCP990_dma.h
 *
 *  Created on: Dec 20, 2026
 *      Author: ZARO
 */

#ifndef INC_MCP990_DMA_H_
#define INC_MCP990_DMA_H_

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
#define MCP_BUSY       -4   // υπαρχει ηδη ενεργη μεταφορα σε εξελιξη

//Για παρακολούθηση της κατάστασης της μεταφοράς DMA
typedef enum
{
    MCP990_DMA_IDLE = 0,
    MCP990_DMA_BUSY,
    MCP990_DMA_DONE,
    MCP990_DMA_ERROR
} MCP990_DMA_State_t;

#ifdef __cplusplus
extern "C" {
#endif

int MCP9902_Init_DMA(I2C_HandleTypeDef *hi2c, uint8_t addr);
int MCP9902_ReadInternal_DMA(void);   /* θερμοκρασία του ίδιου του chip */
int MCP9902_ReadExternal_DMA(void);   /* θερμοκρασία της εξωτερικής διόδου */

float MCP9902_GetTemp_DMA(void); //απλη ληψη της θερμοκρασιας
MCP990_DMA_State_t MCP9902_GetDMAState(void); //Να ξερουμε την τρεχουσα κατασταση
void MCP9902_ClearDMAState(void);//Να επαναφερουμε την κατασταση σε idle επειτα απο done ή χειρισμο σφαλματος

void MCP9902_onMemRxCplt(I2C_HandleTypeDef *hi2c); //για ξεχωριστο callback του MCP
void MCP9902_onError(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* INC_MCP990_DMA_H_ */

