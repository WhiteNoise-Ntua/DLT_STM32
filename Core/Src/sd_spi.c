#include "sd_spi.h"

extern SPI_HandleTypeDef hspi1;

static uint8_t sd_is_sdhc = 0U;

static uint8_t spi_txrx(uint8_t tx)
{
  uint8_t rx = 0xFFU;
  (void)HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1U, 100U);
  return rx;
}

static void cs_low(void)
{
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET);
}

static void cs_high(void)
{
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
  (void)spi_txrx(0xFFU);
}

static uint8_t send_cmd(uint8_t cmd, uint32_t arg, uint8_t crc)
{
  uint8_t r1 = 0xFFU;

  cs_high();
  cs_low();
  (void)spi_txrx(0xFFU);

  (void)spi_txrx((uint8_t)(0x40U | cmd));
  (void)spi_txrx((uint8_t)(arg >> 24));
  (void)spi_txrx((uint8_t)(arg >> 16));
  (void)spi_txrx((uint8_t)(arg >> 8));
  (void)spi_txrx((uint8_t)(arg));
  (void)spi_txrx(crc);

  for (uint16_t i = 0U; i < 16U; i++)
  {
    r1 = spi_txrx(0xFFU);
    if ((r1 & 0x80U) == 0U)
    {
      break;
    }
  }
  return r1;
}

uint8_t SD_SPI_Init(void)
{
  cs_high();
  HAL_Delay(10U);
  for (uint8_t i = 0U; i < 10U; i++)
  {
    (void)spi_txrx(0xFFU);
  }

  if (send_cmd(0U, 0U, 0x95U) != 0x01U)
  {
    cs_high();
    return 0U;
  }

  /* 1. CMD8: έλεγχος SD v2 & τάσης (0x1AA, CRC 0x87) */
    uint8_t r1 = send_cmd(8U, 0x000001AAUL, 0x87U);
    uint8_t ocr[4] = {0};
    if (r1 == 0x01U)
    {
      for (uint8_t i = 0U; i < 4U; i++)
      {
        ocr[i] = spi_txrx(0xFFU);
      }
      if ((ocr[2] != 0x01U) || (ocr[3] != 0xAAU))
      {
        cs_high();
        return 0U;
      }
    }

    /* 2. Βρόχος CMD55 + ACMD41 μέχρι η κάρτα να βγει από idle (R1 == 0x00) */
    uint32_t arg = (r1 == 0x01U) ? 0x40000000UL : 0UL;
    uint16_t retry = 0U;
    do
    {
      (void)send_cmd(55U, 0U, 0xFFU);
      r1 = send_cmd(41U, arg, 0xFFU);
      retry++;
    } while ((r1 != 0x00U) && (retry < 2000U));

    if (r1 != 0x00U)
    {
      cs_high();
      return 0U;
    }

    /* 3. CMD58: διάβασμα OCR για να δούμε αν είναι SDHC/SDXC (bit CCS) */
    sd_is_sdhc = 0U;
    if (r1 == 0x00U)
    {
      if (send_cmd(58U, 0U, 0xFFU) == 0x00U)
      {
        for (uint8_t i = 0U; i < 4U; i++)
        {
          ocr[i] = spi_txrx(0xFFU);
        }
        if ((ocr[0] & 0x40U) != 0U)
        {
          sd_is_sdhc = 1U;
        }
      }
    }

  sd_is_sdhc = 1U;
  cs_high();
  return 1U;
}

uint8_t SD_SPI_ReadBlocks(uint32_t sector, uint8_t *buff, uint32_t count)
{
  if ((buff == NULL) || (count == 0U))
  {
    return 0U;
  }

  for (uint32_t b = 0U; b < count; b++)
  {
    uint32_t addr = (sd_is_sdhc != 0U) ? (sector + b) : ((sector + b) * 512U);
    if (send_cmd(17U, addr, 0xFFU) != 0x00U)
    {
      cs_high();
      return 0U;
    }

    uint8_t token = 0xFFU;
    for (uint32_t t = 0U; t < 50000U; t++)
    {
      token = spi_txrx(0xFFU);
      if (token == 0xFEU)
      {
        break;
      }
    }
    if (token != 0xFEU)
    {
      cs_high();
      return 0U;
    }

    for (uint16_t i = 0U; i < 512U; i++)
    {
      buff[(b * 512U) + i] = spi_txrx(0xFFU);
    }
    (void)spi_txrx(0xFFU); /* CRC hi */
    (void)spi_txrx(0xFFU); /* CRC lo */
  }

  cs_high();
  return 1U;
}

uint8_t SD_SPI_WriteBlocks(uint32_t sector, const uint8_t *buff, uint32_t count)
{
  if ((buff == NULL) || (count == 0U))
  {
    return 0U;
  }

  for (uint32_t b = 0U; b < count; b++)
  {
    uint32_t addr = (sd_is_sdhc != 0U) ? (sector + b) : ((sector + b) * 512U);
    if (send_cmd(24U, addr, 0xFFU) != 0x00U)
    {
      cs_high();
      return 0U;
    }

    (void)spi_txrx(0xFFU);
    (void)spi_txrx(0xFEU);

    for (uint16_t i = 0U; i < 512U; i++)
    {
      (void)spi_txrx(buff[(b * 512U) + i]);
    }
    (void)spi_txrx(0xFFU);
    (void)spi_txrx(0xFFU);

    uint8_t resp = spi_txrx(0xFFU);
    if ((resp & 0x1FU) != 0x05U)
    {
      cs_high();
      return 0U;
    }

    for (uint32_t t = 0U; t < 200000U; t++)
    {
      if (spi_txrx(0xFFU) != 0x00U)
      {
        break;
      }
    }
  }

  cs_high();
  return 1U;
}

uint32_t SD_SPI_GetSectorCount(void)
{
  /* Προσωρινό placeholder μέχρι να μπει CMD9 (CSD). */
  return 0U;
}
