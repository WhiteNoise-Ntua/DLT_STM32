#ifndef LSM6DSO32X_H
#define LSM6DSO32X_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { IMU_IDLE, IMU_BUSY, IMU_DONE, IMU_ERROR } IMU_State_t;

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float temp_c;
} IMU_Data_t;

/* Με polling, μία φορά στην εκκίνηση */
HAL_StatusTypeDef LSM6DSO32X_Init(SPI_HandleTypeDef *hspi);
/* Offset του gyro. Ο αισθητήρας πρέπει να είναι ακίνητος (~2 s) */
HAL_StatusTypeDef LSM6DSO32X_Calibrate(void);

/* Ξεκινούν μια ανάγνωση και επιστρέφουν αμέσως */
HAL_StatusTypeDef LSM6DSO32X_Read_IT(void);
HAL_StatusTypeDef LSM6DSO32X_Read_DMA(void);

/* Αν η κατάσταση είναι DONE, γεμίζει το out, επιστρέφει true και γυρίζει σε IDLE */
uint8_t LSM6DSO32X_GetData(IMU_Data_t *out);
IMU_State_t LSM6DSO32X_GetState(void);

/* Καλούνται από τα callbacks του HAL */
void LSM6DSO32X_OnTxRxCplt(SPI_HandleTypeDef *hspi);
void LSM6DSO32X_OnError(SPI_HandleTypeDef *hspi);

#ifdef __cplusplus
}
#endif
#endif
