/* FatFs disk I/O driver: SD card over SDMMC1 (STM32H753), polling mode */

#ifdef USE_OBSOLETE_USER_CODE_SECTION_0
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */
#endif

/* USER CODE BEGIN DECL */
#include <string.h>
#include "ff_gen_drv.h"
#include "main.h"

extern SD_HandleTypeDef hsd1;   /* ορίζεται στο main.c από το CubeMX */

/* SDMMC_CK = 48 MHz / (2 * SD_CLOCK_DIV) = 12 MHz.
   Αν βγαίνουν σφάλματα CRC/timeout με καλώδια, βάλε 4 (6 MHz). */
#define SD_CLOCK_DIV    2U
#define SD_TIMEOUT_MS   1000U

static volatile DSTATUS Stat = STA_NOINIT;

/* Περιμένει να τελειώσει η κάρτα την εσωτερική της εργασία */
static uint8_t SD_WaitReady(void)
{
  uint32_t start = HAL_GetTick();

  while (HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER)
  {
    if ((HAL_GetTick() - start) >= SD_TIMEOUT_MS)
    {
      return 0U;
    }
  }
  return 1U;
}
/* USER CODE END DECL */

DSTATUS USER_initialize (BYTE pdrv);
DSTATUS USER_status (BYTE pdrv);
DRESULT USER_read (BYTE pdrv, BYTE *buff, DWORD sector, UINT count);
#if _USE_WRITE == 1
  DRESULT USER_write (BYTE pdrv, const BYTE *buff, DWORD sector, UINT count);
#endif
#if _USE_IOCTL == 1
  DRESULT USER_ioctl (BYTE pdrv, BYTE cmd, void *buff);
#endif

Diskio_drvTypeDef  USER_Driver =
{
  USER_initialize,
  USER_status,
  USER_read,
#if  _USE_WRITE
  USER_write,
#endif
#if  _USE_IOCTL == 1
  USER_ioctl,
#endif
};

DSTATUS USER_initialize (BYTE pdrv)
{
  /* USER CODE BEGIN INIT */
  (void)pdrv;
  Stat = STA_NOINIT;

  hsd1.Instance = SDMMC1;
  hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  hsd1.Init.ClockDiv = SD_CLOCK_DIV;

  (void)HAL_SD_DeInit(&hsd1);   /* καθαρή αρχή σε νέα προσπάθεια */

  if (HAL_SD_Init(&hsd1) != HAL_OK)
  {
    return Stat;                /* π.χ. δεν υπάρχει κάρτα */
  }
  if (HAL_SD_ConfigWideBusOperation(&hsd1, SDMMC_BUS_WIDE_4B) != HAL_OK)
  {
    return Stat;
  }
  if (SD_WaitReady() != 0U)
  {
    Stat &= (DSTATUS)~STA_NOINIT;
  }
  return Stat;
  /* USER CODE END INIT */
}

DSTATUS USER_status (BYTE pdrv)
{
  /* USER CODE BEGIN STATUS */
  (void)pdrv;
  return Stat;
  /* USER CODE END STATUS */
}

DRESULT USER_read (BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
  /* USER CODE BEGIN READ */
  (void)pdrv;
  if ((buff == NULL) || (count == 0U))
  {
    return RES_PARERR;
  }
  if ((Stat & STA_NOINIT) != 0U)
  {
    return RES_NOTRDY;
  }
  if ((SD_WaitReady() == 0U) ||
      (HAL_SD_ReadBlocks(&hsd1, (uint8_t *)buff, sector, count, SD_TIMEOUT_MS) != HAL_OK) ||
      (SD_WaitReady() == 0U))
  {
    return RES_ERROR;
  }
  return RES_OK;
  /* USER CODE END READ */
}

#if _USE_WRITE == 1
DRESULT USER_write (BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
  /* USER CODE BEGIN WRITE */
  (void)pdrv;
  if ((buff == NULL) || (count == 0U))
  {
    return RES_PARERR;
  }
  if ((Stat & STA_NOINIT) != 0U)
  {
    return RES_NOTRDY;
  }
  if ((SD_WaitReady() == 0U) ||
      (HAL_SD_WriteBlocks(&hsd1, (uint8_t *)buff, sector, count, SD_TIMEOUT_MS) != HAL_OK) ||
      (SD_WaitReady() == 0U))
  {
    return RES_ERROR;
  }
  return RES_OK;
  /* USER CODE END WRITE */
}
#endif

#if _USE_IOCTL == 1
DRESULT USER_ioctl (BYTE pdrv, BYTE cmd, void *buff)
{
  /* USER CODE BEGIN IOCTL */
  HAL_SD_CardInfoTypeDef info;

  (void)pdrv;
  if ((Stat & STA_NOINIT) != 0U)
  {
    return RES_NOTRDY;
  }
  if (cmd == CTRL_SYNC)
  {
    return (SD_WaitReady() != 0U) ? RES_OK : RES_ERROR;
  }
  if (buff == NULL)
  {
    return RES_PARERR;
  }

  switch (cmd)
  {
    case GET_SECTOR_SIZE:
      *(WORD *)buff = 512U;
      return RES_OK;

    case GET_SECTOR_COUNT:
      if (HAL_SD_GetCardInfo(&hsd1, &info) != HAL_OK)
      {
        return RES_ERROR;
      }
      *(DWORD *)buff = info.LogBlockNbr;
      return RES_OK;

    case GET_BLOCK_SIZE:       /* σε sectors, 1 = άγνωστο */
      *(DWORD *)buff = 1U;
      return RES_OK;

    default:
      return RES_PARERR;
  }
  /* USER CODE END IOCTL */
}
#endif
