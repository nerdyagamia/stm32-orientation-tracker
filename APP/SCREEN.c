/* A compass card that turns round an artificial horizon, and the three angles in numbers. */
#include <math.h>
#include "SCREEN.h"
#include "LINK.h"
#include "../HAL/TFT/TFT_int.h"

#define NIGHT       TFT_RGB(8, 12, 20)
#define CARD        TFT_RGB(22, 30, 46)
#define WHITE       TFT_RGB(240, 244, 248)
#define GREY        TFT_RGB(120, 132, 150)
#define SKY         TFT_RGB(44, 120, 200)
#define EARTH       TFT_RGB(132, 84, 44)
#define RED         TFT_RGB(255, 80, 72)
#define GREEN       TFT_RGB(72, 220, 130)
#define AMBER       TFT_RGB(255, 190, 70)
#define CYAN        TFT_RGB(90, 220, 240)

#define X           64
#define Y           63
#define RING        48          /* the card's edge */
#define BALL        27          /* the horizon's */
#define RAD         0.0174532925f

static s16 whole(f32 v) { return (s16)(v < 0.0f ? v - 0.5f : v + 0.5f); }

static s16 half_width(s16 r, s16 y) { return (s16)sqrtf((f32)(r * r - y * y)); }

static void card(f32 yaw)
{
    static const char NAMES[4][2] = {"N", "E", "S", "W"};
    for (s16 y = -RING; y <= RING; y++)
    {
        s16 w = half_width(RING, y);
        HTFT_vRect(X - w, Y + y, 2 * w + 1, 1, CARD);
    }
    for (u8 i = 0; i < 24; i++)                 /* north is to the right of ahead by as much as we turned left */
    {
        f32 a = (yaw + 15.0f * i) * RAD, s = sinf(a), c = cosf(a);
        if (i % 6 == 0)
        {
            HTFT_vText(whole(X + 38.0f * s) - 2, whole(Y - 38.0f * c) - 3, NAMES[i / 6], 1, i ? WHITE : RED);
            HTFT_vLine(whole(X + RING * s), whole(Y - RING * c), whole(X + 45.0f * s), whole(Y - 45.0f * c), i ? WHITE : RED);
        }
        else
        {
            f32 in = (i % 2) ? 45.0f : 42.0f;
            HTFT_vLine(whole(X + RING * s), whole(Y - RING * c), whole(X + in * s), whole(Y - in * c), GREY);
        }
    }
    for (s16 i = 0; i < 6; i++) HTFT_vRect(X - i, Y - RING - 1 - i, 2 * i + 1, 1, AMBER);      /* ahead */
}

static void horizon(f32 roll, f32 pitch)
{
    f32 s = sinf(roll * RAD), c = cosf(roll * RAD), off = pitch * 0.6f;      /* dots for a degree */
    for (s16 y = -BALL; y <= BALL; y++)
    {
        s16 w = half_width(BALL, y);
        for (s16 x = -w; x <= w; x++)
        {
            f32 above = -y * c - x * s - off;
            HTFT_vDot(X + x, Y + y, above > 0.7f ? SKY : above < -0.7f ? EARTH : WHITE);
        }
    }
    HTFT_vRect(X - 14, Y, 9, 2, AMBER);          /* ourselves */
    HTFT_vRect(X + 6, Y, 9, 2, AMBER);
    HTFT_vRect(X - 1, Y, 3, 2, AMBER);
}

/* "-123.4" with leading spaces. nano's printf has no floats, and this is quicker anyway. */
static void angle(f32 v, char out[7])
{
    s32 n = (s32)(v * 10.0f + (v < 0.0f ? -0.5f : 0.5f));
    u8 minus = n < 0;
    if (minus) n = -n;
    out[6] = 0;
    out[5] = (char)('0' + n % 10);
    out[4] = '.';
    n /= 10;
    s8 i = 3;
    do { out[i--] = (char)('0' + n % 10); n /= 10; } while (n && i >= 0);
    if (minus && i >= 0) out[i--] = '-';
    while (i >= 0) out[i--] = ' ';
}

void SCREEN_vDraw(const char *A_pcSensor, const FUSION_Angles_t *A_pxAngles, u8 A_u8Flags, u8 A_u8Pictures)
{
    char text[7], rate[8] = "  0 FPS";
    u8 letters = 0;
    while (A_pcSensor[letters]) letters++;

    HTFT_vRect(0, 0, TFT_WIDTH, TFT_HEIGHT, NIGHT);
    HTFT_vText((TFT_WIDTH - 6 * letters) / 2, 1, A_pcSensor, 1, GREY);
    card(A_pxAngles->Yaw);
    horizon(A_pxAngles->Roll, A_pxAngles->Pitch);

    angle(A_pxAngles->Yaw, text);
    HTFT_vText(2, 115, "YAW", 2, CYAN);
    HTFT_vText(50, 115, text, 2, WHITE);
    HTFT_vText(2, 135, "ROLL", 1, GREY);
    angle(A_pxAngles->Roll, text);
    HTFT_vText(26, 135, text, 1, WHITE);
    HTFT_vText(66, 135, "PITCH", 1, GREY);
    angle(A_pxAngles->Pitch, text);
    HTFT_vText(91, 135, text, 1, WHITE);

    const char *said = "COMPASS OK";
    u16 colour = GREEN;
    if (!(A_u8Flags & LINK_MOTION_OK))       { said = "NO SENSOR";   colour = RED; }
    else if (!(A_u8Flags & LINK_MAG_OK))     { said = "NO COMPASS";  colour = RED; }
    else if (!(A_u8Flags & LINK_MAG_USED))   { said = "MAGNET NEAR"; colour = AMBER; }
    else if (!(A_u8Flags & LINK_CALIBRATED)) { said = "CALIBRATE";   colour = AMBER; }
    HTFT_vText(2, 150, said, 1, colour);
    if (A_u8Pictures >= 100) rate[0] = '1';
    if (A_u8Pictures >= 10) rate[1] = (char)('0' + A_u8Pictures / 10 % 10);
    rate[2] = (char)('0' + A_u8Pictures % 10);
    HTFT_vText(84, 150, rate, 1, GREY);
}

void SCREEN_vMessage(const char *const A_ppcLines[4], u8 A_u8Percent)
{
    HTFT_vRect(0, 0, TFT_WIDTH, TFT_HEIGHT, NIGHT);
    for (u8 i = 0; i < 4; i++)
        if (A_ppcLines[i]) HTFT_vText(4, 20 + 20 * i, A_ppcLines[i], i ? 1 : 2, i ? WHITE : CYAN);
    if (A_u8Percent <= 100)
    {
        HTFT_vRect(4, 120, 120, 10, CARD);
        HTFT_vRect(4, 120, (s16)(A_u8Percent * 120 / 100), 10, GREEN);
    }
}
