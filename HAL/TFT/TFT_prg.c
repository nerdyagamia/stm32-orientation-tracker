/*
 * TFT_prg.c
 *
 *  Created on: Sep 1, 2026
 *      Author: Hager Adel
 *
 * The start of the screen is as it was. Drawing goes into memory now, and the DMA sends it.
 */

#include "../../LIB/STD_TYPES.h"
#include "../../LIB/BIT_MATH.h"

#include "../../MCAL/GPIO/GPIO_int.h"
#include "../../MCAL/SPI/SPI_int.h"
#include "../../MCAL/SYSTICK/SYSTICK_int.h"

#include "TFT_int.h"
#include "TFT_font.h"

typedef u32 __attribute__((may_alias)) two_dots_t;
static u16 __attribute__((aligned(4))) G_u16Picture[TFT_HEIGHT][TFT_WIDTH];
static u32 G_u32Sent[TFT_HEIGHT];               /* a mark of each row as it is on the glass */

GPIOx_PinConfig_t TFT_RST_PIN={
		.Port = GPIO_PORTA,
		.Pin = GPIO_PIN0,
		.Mode = GPIO_MODE_OUTPUT,
		.Speed = GPIO_SPEED_HIGH,
		.OutputType = GPIO_OT_PUSHPULL
};

// SEND DATA 1-> HIGH
// SEND CMD 0 -> LOW
GPIOx_PinConfig_t TFT_A0_PIN={
		.Port = GPIO_PORTA,
		.Pin = GPIO_PIN1,
		.Mode = GPIO_MODE_OUTPUT,
		.Speed = GPIO_SPEED_HIGH,
		.OutputType = GPIO_OT_PUSHPULL
};

static void Reset_Seq(void)
{
    MGPIO_vSetPinValue(TFT_RST_PIN.Port, TFT_RST_PIN.Pin, GPIO_HIGH);
    MSYSTICK_vSetDelay_ms(1); // Ensure HIGH

    MGPIO_vSetPinValue(TFT_RST_PIN.Port, TFT_RST_PIN.Pin, GPIO_LOW);
    MSYSTICK_vSetDelay_ms(2); // Hold LOW for >10us to trigger reset

    MGPIO_vSetPinValue(TFT_RST_PIN.Port, TFT_RST_PIN.Pin, GPIO_HIGH);
    MSYSTICK_vSetDelay_ms(120); // Wait for boot
}

static void Write_cmd(u8 A_u8cmd)
{
	MGPIO_vSetPinValue(TFT_A0_PIN.Port, TFT_A0_PIN.Pin, GPIO_LOW);
	MSPI_u8Transceive(A_u8cmd);
	while(MSPI_u8OnTheWire());
}

static void Write_data(u8 A_u8data)
{
	MGPIO_vSetPinValue(TFT_A0_PIN.Port, TFT_A0_PIN.Pin, GPIO_HIGH);
	MSPI_u8Transceive(A_u8data);
	while(MSPI_u8OnTheWire());
}

void HTFT_vInit(void)
{
    // PIN CONFIG
    MGPIO_vPinInit(&TFT_RST_PIN);
    MGPIO_vPinInit(&TFT_A0_PIN);

    // SPI
    MSPI_vInit();

    // Hardware Reset
    Reset_Seq();

    // Software Reset
    Write_cmd(0x01);
    MSYSTICK_vSetDelay_ms(150);

    // Sleep Out
    Write_cmd(0x11);
    MSYSTICK_vSetDelay_ms(150); // MUST be >120ms

    // Color Mode (16-bit RGB565)
    Write_cmd(0x3A);
    Write_data(0x05);

    // Memory Access Control (Orientation)
    Write_cmd(0x36);
    Write_data(0x00);

    // All black before it is switched on, so that no old picture is seen
    for(u16 y = 0; y < TFT_HEIGHT; y++) G_u32Sent[y] = ~0UL;
    HTFT_vShow();
    while(HTFT_u8Busy());

    // Display On
    Write_cmd(0x29);
}

static void window(u8 first, u8 last)
{
    Write_cmd(0x2A);
    Write_data(0); Write_data(0); Write_data(0); Write_data(TFT_WIDTH - 1);
    Write_cmd(0x2B);
    Write_data(0); Write_data(first); Write_data(0); Write_data(last);
    Write_cmd(0x2C);
    MGPIO_vSetPinValue(TFT_A0_PIN.Port, TFT_A0_PIN.Pin, GPIO_HIGH);
}

void HTFT_vShow(void)
{
    s16 first = -1, last = 0;
    while(HTFT_u8Busy());
    for(s16 y = 0; y < TFT_HEIGHT; y++)
    {
        const two_dots_t *dots = (const two_dots_t *)(const void *)G_u16Picture[y];
        u32 mark = 2166136261UL;
        for(u8 i = 0; i < TFT_WIDTH / 2; i++) mark = (mark ^ dots[i]) * 16777619UL;
        if(mark == G_u32Sent[y]) continue;
        G_u32Sent[y] = mark;
        if(first < 0) first = y;
        last = y;
    }
    if(first < 0) return;
    window((u8)first, (u8)last);
    MSPI_vSendDMA((const u8 *)G_u16Picture[first], (u16)((last - first + 1) * TFT_WIDTH * 2));
}

u8 HTFT_u8Busy(void) { return MSPI_u8Busy(); }

void HTFT_vDot(s16 x, s16 y, u16 colour)
{
    if(x >= 0 && x < TFT_WIDTH && y >= 0 && y < TFT_HEIGHT) G_u16Picture[y][x] = colour;
}

void HTFT_vRect(s16 x, s16 y, s16 w, s16 h, u16 colour)
{
    s16 u = x + w, v = y + h;
    if(x < 0) x = 0;
    if(y < 0) y = 0;
    if(u > TFT_WIDTH) u = TFT_WIDTH;
    if(v > TFT_HEIGHT) v = TFT_HEIGHT;
    for(; y < v; y++)
        for(s16 i = x; i < u; i++) G_u16Picture[y][i] = colour;
}

void HTFT_vLine(s16 x0, s16 y0, s16 x1, s16 y1, u16 colour)
{
    s16 dx = x1 > x0 ? x1 - x0 : x0 - x1, dy = y1 > y0 ? y0 - y1 : y1 - y0;
    s16 sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, off = dx + dy;
    for(;;)
    {
        HTFT_vDot(x0, y0, colour);
        if(x0 == x1 && y0 == y1) return;
        s16 twice = 2 * off;
        if(twice >= dy) { off += dy; x0 += sx; }
        if(twice <= dx) { off += dx; y0 += sy; }
    }
}

void HTFT_vText(s16 x, s16 y, const char *text, u8 size, u16 colour)
{
    for(; *text; text++, x += 6 * size)
    {
        u8 c = (u8)*text;
        if(c < 32 || c > 127) continue;
        for(u8 i = 0; i < 5; i++)
            for(u8 j = 0; j < 8; j++)
                if(TFT_Font5x7[c - 32][i] >> j & 1) HTFT_vRect(x + i * size, y + j * size, size, size, colour);
    }
}
