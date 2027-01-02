#ifndef APP_LINK_H_
#define APP_LINK_H_
#include "FUSION.h"

/*
 * From the STM32 to the ESP32: USART1, PA9 (TX) to IO16, 115200 bits a second, 50 times a second.
 * 16 bytes, numbers with the low byte first:
 *
 *   0  0xA5            4..7    milliseconds since the start     14, 15  CRC-16/CCITT-FALSE of bytes 2 to 13
 *   1  0x5A            8, 9    roll  in 0.01 degrees
 *   2  counts up       10, 11  pitch
 *   3  flags           12, 13  yaw
 */
#define LINK_BAUD           115200UL
#define LINK_BYTES          16

#define LINK_MOTION_OK      (1U << 0)   /* the gyroscope and accelerometer answer */
#define LINK_MAG_OK         (1U << 1)   /* the compass answers */
#define LINK_MAG_USED       (1U << 2)   /* and its field looks like the earth's */
#define LINK_CALIBRATED     (1U << 3)
#define LINK_AT_REST        (1U << 4)
#define LINK_CALIBRATING    (1U << 5)

void LINK_vSend(const FUSION_Angles_t *A_pxAngles, u8 A_u8Flags, u32 A_u32Millis);

#endif
