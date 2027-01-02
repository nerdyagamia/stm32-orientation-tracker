/*
 * Orientation on an STM32F401 "Black Pill".
 *
 *   TIM3, 200 times a second   reads the sensors, works out the angles, and hands them to the ESP32 50 times a second
 *   DMA                        carries the picture to the screen
 *   main loop                  draws, in the time that is left
 *
 * So the screen can never hold up the angles, which is what used to make it lag.
 *
 * The button on PB0, held for a second, starts the calibration of the compass.
 */
#include "../LIB/STD_TYPES.h"
#include "../LIB/BIT_MATH.h"

#include "../MCAL/RCC/RCC_int.h"
#include "../MCAL/GPIO/GPIO_int.h"
#include "../MCAL/SYSTICK/SYSTICK_int.h"
#include "../MCAL/I2C/I2C_int.h"
#include "../MCAL/UART/UART_int.h"
#include "../MCAL/TIM/TIM_int.h"
#include "../MCAL/NVIC/NVIC_int.h"

#include "../HAL/TFT/TFT_int.h"
#include "../HAL/SENSORS/SENSORS_int.h"

#include "CALIB.h"
#include "FUSION.h"
#include "LINK.h"
#include "SCREEN.h"

#define RATE            200U        /* readings a second */
#define MS_PER_TICK     (1000U / RATE)
#define MAG_EVERY       4U          /* ticks: the compass 50 times a second */
#define LINK_EVERY      4U
#define HELD            (RATE)      /* ticks the button is held for a calibration */

#define NO_INTERRUPTS() __asm volatile ("cpsid i" ::: "memory")
#define INTERRUPTS()    __asm volatile ("cpsie i" ::: "memory")
#define SLEEP()         __asm volatile ("wfi")

static CALIB_t G_xCal;
static volatile u32 G_u32Ticks;
static volatile u8 G_u8Flags, G_u8Percent, G_u8Collecting;
static FUSION_Angles_t G_xAngles;

static void on_tick(void)
{
    static u8 L_u8Misses, L_u8MagMisses;
    f32 gyro[3], accel[3], mag[3];
    u32 tick = ++G_u32Ticks;
    u8 flags = G_u8Flags & LINK_CALIBRATED;

    u8 compass = 0;

    if (tick % MAG_EVERY == 0)
    {
        compass = HSENSORS_u8ReadCompass(mag);
        if (compass) L_u8MagMisses = 0;
        else if (L_u8MagMisses < 255) L_u8MagMisses++;
    }
    if (HSENSORS_u8ReadMotion(gyro, accel))
    {
        f32 raw[3] = {accel[0], accel[1], accel[2]};
        L_u8Misses = 0;
        CALIB_vAccel(&G_xCal, accel);
        FUSION_vMotion(gyro, accel);
        if (compass)
        {
            if (G_u8Collecting) G_u8Percent = CALIB_u8Add(raw, mag);
            CALIB_vMag(&G_xCal, mag);
            FUSION_vMag(mag);
        }
    }
    else if (L_u8Misses < 255) L_u8Misses++;

    FUSION_vGet(&G_xAngles);
    if (L_u8Misses < 10) flags |= LINK_MOTION_OK;           /* a single one that failed does not count */
    if (L_u8MagMisses < 10) flags |= LINK_MAG_OK | (G_xAngles.MagUsed ? LINK_MAG_USED : 0);
    if (G_xAngles.AtRest) flags |= LINK_AT_REST;
    if (G_u8Collecting) flags |= LINK_CALIBRATING;
    G_u8Flags = flags;
    if (tick % LINK_EVERY == 2) LINK_vSend(&G_xAngles, flags, tick * MS_PER_TICK);
}

static void hardware(void)
{
    MRCC_vInit();
    MRCC_vEnableCLK(RCC_AHB1, RCC_GPIOA);
    MRCC_vEnableCLK(RCC_AHB1, RCC_GPIOB);
    MRCC_vEnableCLK(RCC_AHB1, 22);      // DMA2
    MRCC_vEnableCLK(RCC_APB1, 1);       // TIM3
    MRCC_vEnableCLK(RCC_APB1, 21);      // I2C1
    MRCC_vEnableCLK(RCC_APB2, 4);       // USART1
    MRCC_vEnableCLK(RCC_APB2, 12);      // SPI1

    static GPIOx_PinConfig_t L_xPins[] = {
        // I2C1: SCL, SDA
        {.Port = GPIO_PORTB, .Pin = GPIO_PIN6, .Mode = GPIO_MODE_ALF, .Speed = GPIO_SPEED_HIGH, .OutputType = GPIO_OT_OPENDRAIN, .PullType = GPIO_PULL_UP, .AltFunc = GPIO_AF4},
        {.Port = GPIO_PORTB, .Pin = GPIO_PIN7, .Mode = GPIO_MODE_ALF, .Speed = GPIO_SPEED_HIGH, .OutputType = GPIO_OT_OPENDRAIN, .PullType = GPIO_PULL_UP, .AltFunc = GPIO_AF4},
        // SPI1: SCK, MOSI
        {.Port = GPIO_PORTA, .Pin = GPIO_PIN5, .Mode = GPIO_MODE_ALF, .Speed = GPIO_SPEED_HIGH, .OutputType = GPIO_OT_PUSHPULL, .PullType = GPIO_NO_PULL, .AltFunc = GPIO_AF5},
        {.Port = GPIO_PORTA, .Pin = GPIO_PIN7, .Mode = GPIO_MODE_ALF, .Speed = GPIO_SPEED_HIGH, .OutputType = GPIO_OT_PUSHPULL, .PullType = GPIO_NO_PULL, .AltFunc = GPIO_AF5},
        // USART1: TX, RX
        {.Port = GPIO_PORTA, .Pin = GPIO_PIN9, .Mode = GPIO_MODE_ALF, .Speed = GPIO_SPEED_HIGH, .OutputType = GPIO_OT_PUSHPULL, .PullType = GPIO_NO_PULL, .AltFunc = GPIO_AF7},
        {.Port = GPIO_PORTA, .Pin = GPIO_PIN10, .Mode = GPIO_MODE_ALF, .Speed = GPIO_SPEED_HIGH, .OutputType = GPIO_OT_PUSHPULL, .PullType = GPIO_PULL_UP, .AltFunc = GPIO_AF7},
        // The button, to GND
        {.Port = GPIO_PORTB, .Pin = GPIO_PIN0, .Mode = GPIO_MODE_INPUT, .PullType = GPIO_PULL_UP},
    };
    for (u8 i = 0; i < sizeof L_xPins / sizeof *L_xPins; i++) MGPIO_vPinInit(&L_xPins[i]);

    MSYSTIC_Config_t L_xClock = {.InterruptEnable = INT_DISABLE, .CLK_SRC = CLK_SRC_AHB_8};
    MSYSTICK_vInit(&L_xClock);
    MUSART_vInit(LINK_BAUD);
    MNVIC_vEnable_Peripheral_INT(37);   // USART1, which sends byte after byte
    MI2C_vInit();
    HTFT_vInit();
}

static void show(const char *a, const char *b, const char *c, const char *d, u8 percent)
{
    const char *const lines[4] = {a, b, c, d};
    while (HTFT_u8Busy());
    SCREEN_vMessage(lines, percent);
    HTFT_vShow();
}

static void wait(u32 ms)
{
    u32 start = G_u32Ticks;
    while ((G_u32Ticks - start) * MS_PER_TICK < ms) SLEEP();
}

static void calibrate(void)
{
    u32 start = G_u32Ticks;
    CALIB_t cal = G_xCal;
    CALIB_vBegin();
    G_u8Percent = 0;
    G_u8Collecting = 1;
    while (G_u8Percent < 100 && G_u32Ticks - start < 90U * RATE)
        show("TURN IT", "slowly, each of its", "six sides down once,", "and round itself", G_u8Percent);
    G_u8Collecting = 0;
    show("WAIT", "working it out", 0, 0, 255);
    while (HTFT_u8Busy());

    CALIB_Result_t said = CALIB_xSolve(&cal, HSENSORS_u8CompassApart());
    if (said == CALIB_OK)
    {
        u8 kept;
        NO_INTERRUPTS();                                    /* the flash cannot be read while it is written */
        kept = CALIB_u8Save(&cal);
        G_xCal = cal;
        FUSION_vInit(RATE);
        G_u8Flags |= LINK_CALIBRATED;
        INTERRUPTS();
        show("DONE", kept ? "and saved in flash" : "but not saved", "Put it down for 2 s", 0, 255);
    }
    else if (said == CALIB_DISTURBED) show("AGAIN", "Something magnetic is", "near. Go away from", "iron and speakers", 255);
    else show("AGAIN", "Not every side was", "seen. The old values", "stay", 255);
    wait(2500);
    if (said == CALIB_OK)                                   /* again, now that it lies still */
    {
        NO_INTERRUPTS();
        FUSION_vInit(RATE);
        INTERRUPTS();
    }
}

int main(void)
{
    u8 pictures = 0, each = 0;
    u32 second = 0, pressed = 0, looked = 0;
    FUSION_Angles_t angles;

    hardware();
    HSENSORS_u8Init();                                      /* one that is missing is told on the screen */
    if (CALIB_u8Load(&G_xCal)) G_u8Flags = LINK_CALIBRATED;
    FUSION_vInit(RATE);

    TIM_voidInit(TIM_3);
    TIM_voidSetTimeBaseFrequency(TIM_3, RATE);
    TIM_voidSetCallback(TIM_3, on_tick);
    TIM_voidEnableInterrupt(TIM_3);
    TIM_voidStart(TIM_3);

    while (1)
    {
        if (HTFT_u8Busy()) continue;

        NO_INTERRUPTS();
        angles = G_xAngles;
        u8 flags = G_u8Flags;
        u32 now = G_u32Ticks;
        INTERRUPTS();

        SCREEN_vDraw(HSENSORS_pcName(), &angles, flags, each);
        HTFT_vShow();
        pictures++;
        if (now - second >= RATE) { each = pictures; pictures = 0; second = now; }

        /* Not there, or it lost its supply for a moment: look for it again each second */
        if (flags & LINK_MOTION_OK) looked = now;
        else if (now - looked >= RATE)
        {
            TIM_voidDisableInterrupt(TIM_3);                /* the bus is ours meanwhile */
            if (HSENSORS_u8Init() & SENSORS_MOTION) FUSION_vInit(RATE);
            TIM_voidEnableInterrupt(TIM_3);
            looked = now;
        }

        if (MGPIO_u8GetPinValue(GPIO_PORTB, GPIO_PIN0) == GPIO_HIGH) pressed = now;
        else if (now - pressed >= HELD) { calibrate(); pressed = G_u32Ticks; }
    }
}
