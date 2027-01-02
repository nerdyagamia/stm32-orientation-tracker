#ifndef APP_SCREEN_H_
#define APP_SCREEN_H_
#include "FUSION.h"

/* Draws the whole picture into memory; HTFT_vShow() sends it. A_u8Flags: as in LINK.h */
void SCREEN_vDraw(const char *A_pcSensor, const FUSION_Angles_t *A_pxAngles, u8 A_u8Flags, u8 A_u8Pictures);

/* One large sentence of up to four lines, and a bar from 0 to 100 (more: no bar) */
void SCREEN_vMessage(const char *const A_ppcLines[4], u8 A_u8Percent);

#endif
