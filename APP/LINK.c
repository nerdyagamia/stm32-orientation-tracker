#include "LINK.h"
#include "../MCAL/UART/UART_int.h"

static u8 G_u8Bytes[LINK_BYTES], G_u8Count;

static void put16(u8 at, u16 value)
{
    G_u8Bytes[at] = (u8)value;
    G_u8Bytes[at + 1] = (u8)(value >> 8);
}

static s16 hundredths(f32 a) { return (s16)(a * 100.0f + (a < 0.0f ? -0.5f : 0.5f)); }

void LINK_vSend(const FUSION_Angles_t *A_pxAngles, u8 A_u8Flags, u32 A_u32Millis)
{
    u16 crc = 0xFFFF;
    if (MUSART_u8Sending()) return;             /* cannot be: 16 bytes take 1.4 ms of the 20 */
    G_u8Bytes[0] = 0xA5;
    G_u8Bytes[1] = 0x5A;
    G_u8Bytes[2] = G_u8Count++;
    G_u8Bytes[3] = A_u8Flags;
    put16(4, (u16)A_u32Millis);
    put16(6, (u16)(A_u32Millis >> 16));
    put16(8, (u16)hundredths(A_pxAngles->Roll));
    put16(10, (u16)hundredths(A_pxAngles->Pitch));
    put16(12, (u16)hundredths(A_pxAngles->Yaw));
    for (u8 i = 2; i < 14; i++)
    {
        crc ^= (u16)(G_u8Bytes[i] << 8);
        for (u8 b = 0; b < 8; b++) crc = (u16)((crc & 0x8000U) ? (crc << 1) ^ 0x1021U : crc << 1);
    }
    put16(14, crc);
    MUSART_vSendStringAsynch(G_u8Bytes, LINK_BYTES);
}
