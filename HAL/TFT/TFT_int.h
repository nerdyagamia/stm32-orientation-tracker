#ifndef HAL_TFT_TFT_INT_H_
#define HAL_TFT_TFT_INT_H_
#include "../../LIB/STD_TYPES.h"

/*
 * An ST7735 of 128 x 160. Everything is drawn in memory first. HTFT_vShow() then sends the rows that changed through
 * the DMA and returns at once, so the processor never waits for the screen and nothing flickers.
 */
#define TFT_WIDTH       128
#define TFT_HEIGHT      160

/* Red, green and blue from 0 to 255, in the order of bytes that the screen wants */
#define TFT_RGB(r, g, b)    ((u16)((((g) & 0x1C) << 11) | (((b) & 0xF8) << 5) | ((r) & 0xF8) | ((g) >> 5)))

void HTFT_vInit(void);

void HTFT_vShow(void);
u8   HTFT_u8Busy(void);                         /* 1: still sending. Draw only when it is 0 */

void HTFT_vRect(s16 x, s16 y, s16 w, s16 h, u16 colour);
void HTFT_vDot(s16 x, s16 y, u16 colour);
void HTFT_vLine(s16 x0, s16 y0, s16 x1, s16 y1, u16 colour);
void HTFT_vText(s16 x, s16 y, const char *text, u8 size, u16 colour);        /* 6 x 8 dots for a letter, times size */

#endif
