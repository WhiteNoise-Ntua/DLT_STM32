#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include "fatfs.h"

FRESULT  Logger_Init(void);                         /* mount + νέο αρχείο LOGnnn.CSV */
void     Logger_Push(uint32_t time_ms, float alt_m);/* βάζει δείγμα στον buffer */
void     Logger_Service(void);                      /* αδειάζει τον buffer στην κάρτα */
void     Logger_Stop(void);                         /* γράφει ό,τι μένει και κλείνει */
uint32_t Logger_Dropped(void);                      /* δείγματα που χάθηκαν */

#endif
