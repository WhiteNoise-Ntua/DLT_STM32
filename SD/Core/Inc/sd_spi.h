#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdint.h>
#include "main.h"

uint8_t SD_SPI_Init(void);
uint8_t SD_SPI_ReadBlocks(uint32_t sector, uint8_t *buff, uint32_t count);
uint8_t SD_SPI_WriteBlocks(uint32_t sector, const uint8_t *buff, uint32_t count);
uint32_t SD_SPI_GetSectorCount(void);

#endif
