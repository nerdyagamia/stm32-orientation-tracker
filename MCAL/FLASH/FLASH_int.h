#ifndef MCAL_FLASH_FLASH_INT_H_
#define MCAL_FLASH_FLASH_INT_H_
#include "../../LIB/STD_TYPES.h"

/* Wait states for 84 MHz at 3.3 V, with the caches on. Must come before the clock is raised. */
void MFLASH_vSetFor84MHz(void);

/* A few bytes that stay without power, in sector 5: the last 128 KB, far behind the program. */
void MFLASH_vRead(void *A_pvTo, u32 A_u32Bytes);
u8   MFLASH_u8Write(const void *A_pvFrom, u32 A_u32Bytes);    /* whole words; 1: written and read back */

#endif
