#include "logger.h"
#include <stdio.h>
#include <string.h>

#define BUF_SIZE        64U      /* δύναμη του 2 */
#define SYNC_PERIOD_MS  1000U

typedef struct {
  uint32_t time_ms;
  float    alt_m;
} Sample;

static Sample            buf[BUF_SIZE];
static volatile uint16_t head;      /* γράφει μόνο η Push */
static volatile uint16_t tail;      /* γράφει μόνο η Service */
static volatile uint32_t dropped;

static FATFS    fs;
static FIL      file;
static uint8_t  active;
static uint32_t last_sync_ms;
static char     name[16];

static void LogEvent(const char *event)
{
  static FIL ev;
  char line[64];
  UINT bw;

  if (f_open(&ev, "EVENTS.CSV", FA_OPEN_ALWAYS | FA_WRITE) != FR_OK) return;
  int len = snprintf(line, sizeof(line), "%s,%lu,%s\r\n",
                     name, (unsigned long)HAL_GetTick(), event);
  if ((f_lseek(&ev, f_size(&ev)) == FR_OK) && (len > 0))
  {
    (void)f_write(&ev, line, (UINT)len, &bw);
  }
  (void)f_close(&ev);
}

static void Fail(void)
{
  active = 0U;
  LogEvent("SD_WRITE_ERR");
  (void)f_close(&file);
}

FRESULT Logger_Init(void)
{
  FRESULT res = f_mount(&fs, USERPath, 1);
  if (res != FR_OK) return res;

  /* Πρώτο ελεύθερο όνομα, ώστε να μη σβήνονται παλιές καταγραφές */
  res = FR_EXIST;
  for (unsigned i = 0U; (i < 1000U) && (res == FR_EXIST); i++)
  {
    snprintf(name, sizeof(name), "LOG%03u.CSV", i);
    res = f_open(&file, name, FA_CREATE_NEW | FA_WRITE);
  }
  if (res != FR_OK) return res;

  const char *hdr = "time_ms,alt_m\r\n";
  UINT bw = 0U;
  res = f_write(&file, hdr, (UINT)strlen(hdr), &bw);
  if (res == FR_OK) res = f_sync(&file);
  if (res != FR_OK) return res;

  head = tail = 0U;
  dropped = 0U;
  last_sync_ms = HAL_GetTick();
  active = 1U;
  LogEvent("BOOT");
  return FR_OK;
}

void Logger_Push(uint32_t time_ms, float alt_m)
{
  uint16_t next = (uint16_t)((head + 1U) & (BUF_SIZE - 1U));

  if (next == tail)
  {
    dropped++;
    return;
  }
  buf[head].time_ms = time_ms;
  buf[head].alt_m = alt_m;
  head = next;
}

void Logger_Service(void)
{
  if (active == 0U) return;

  while (tail != head)
  {
    char line[64];
    UINT bw = 0U;
    int len = snprintf(line, sizeof(line), "%lu,%.2f\r\n",
                       (unsigned long)buf[tail].time_ms, (double)buf[tail].alt_m);

    if ((len <= 0) || ((size_t)len >= sizeof(line)))
    {
      tail = (uint16_t)((tail + 1U) & (BUF_SIZE - 1U));
      continue;
    }
    if ((f_write(&file, line, (UINT)len, &bw) != FR_OK) || (bw != (UINT)len))
    {
      Fail();
      return;
    }
    tail = (uint16_t)((tail + 1U) & (BUF_SIZE - 1U));
  }

  if ((HAL_GetTick() - last_sync_ms) >= SYNC_PERIOD_MS)
  {
    if (f_sync(&file) != FR_OK)
    {
      Fail();
      return;
    }
    last_sync_ms = HAL_GetTick();
  }
}

void Logger_Stop(void)
{
  Logger_Service();
  if (active == 0U) return;

  active = 0U;
  (void)f_close(&file);
  LogEvent("STOP");
}

uint32_t Logger_Dropped(void)
{
  return dropped;
}
