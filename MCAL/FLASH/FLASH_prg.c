#include "FLASH_int.h"

#define FLASH_ACR   (*(volatile u32 *)0x40023C00U)
#define FLASH_KEYR  (*(volatile u32 *)0x40023C04U)
#define FLASH_SR    (*(volatile u32 *)0x40023C0CU)
#define FLASH_CR    (*(volatile u32 *)0x40023C10U)

#define KEPT        0x08020000U     /* sector 5 of the STM32F401xC */
#define SECTOR      5U
#define BUSY        (1UL << 16)
#define ERRORS      0xF0U           /* WRPERR, PGAERR, PGPERR, PGSERR */

void MFLASH_vSetFor84MHz(void)
{
    FLASH_ACR = (1U << 10) | (1U << 9) | (1U << 8) | 2U;    /* data and instruction cache, prefetch, 2 waits */
    while ((FLASH_ACR & 0xFU) != 2U);
}

void MFLASH_vRead(void *A_pvTo, u32 A_u32Bytes)
{
    u8 *to = A_pvTo;
    for (u32 i = 0; i < A_u32Bytes; i++) to[i] = ((const volatile u8 *)KEPT)[i];
}

u8 MFLASH_u8Write(const void *A_pvFrom, u32 A_u32Bytes)
{
    const u32 *from = A_pvFrom;
    u32 words = A_u32Bytes / 4U;
    u8 good = 1;

    FLASH_KEYR = 0x45670123U;
    FLASH_KEYR = 0xCDEF89ABU;
    while (FLASH_SR & BUSY);
    FLASH_SR = ERRORS;

    FLASH_CR = (2U << 8) | (SECTOR << 3) | (1U << 1);       /* 32 bits at a time, erase sector 5 */
    FLASH_CR |= 1UL << 16;
    while (FLASH_SR & BUSY);

    FLASH_CR = (2U << 8) | 1U;
    for (u32 i = 0; i < words; i++)
    {
        ((volatile u32 *)KEPT)[i] = from[i];
        while (FLASH_SR & BUSY);
    }
    if (FLASH_SR & ERRORS) good = 0;
    FLASH_CR = 1UL << 31;                                   /* locked again */

    FLASH_ACR &= ~(1U << 10);                               /* what the data cache held is old now */
    FLASH_ACR |= 1U << 12;
    FLASH_ACR &= ~(1U << 12);
    FLASH_ACR |= 1U << 10;
    for (u32 i = 0; i < words; i++)
        if (((const volatile u32 *)KEPT)[i] != from[i]) good = 0;
    return good;
}
