#include "../../MCAL/I2C/I2C_int.h"
#include "../../MCAL/SYSTICK/SYSTICK_int.h"
#include "MPU6050_int.h"

#define SMPLRT_DIV      0x19
#define CONFIG          0x1A
#define GYRO_CONFIG     0x1B
#define ACCEL_CONFIG    0x1C
#define ACCEL_XOUT_H    0x3B
#define PWR_MGMT_1      0x6B

#define PER_G           8192.0f
#define RAD_PER_STEP    (0.0174532925f / 16.4f)

static u8 G_u8Address;

u8 HMPU6050_u8Init(void)
{
    u8 good;
    for (G_u8Address = 0x68; G_u8Address <= 0x69; G_u8Address++)        /* AD0 low or high */
        if (MI2C_u8WriteRegister(G_u8Address, PWR_MGMT_1, 0x80)) break;
    if (G_u8Address > 0x69) return 0;
    MSYSTICK_vSetDelay_ms(100);                                         /* after its reset */
    good  = MI2C_u8WriteRegister(G_u8Address, PWR_MGMT_1, 0x01);        /* awake, clock of the gyroscope */
    MSYSTICK_vSetDelay_ms(30);
    good &= MI2C_u8WriteRegister(G_u8Address, CONFIG, 0x03);            /* 44 Hz accelerometer, 42 Hz gyroscope */
    good &= MI2C_u8WriteRegister(G_u8Address, SMPLRT_DIV, 4);           /* 1000 / (1 + 4) */
    good &= MI2C_u8WriteRegister(G_u8Address, GYRO_CONFIG, 3U << 3);
    good &= MI2C_u8WriteRegister(G_u8Address, ACCEL_CONFIG, 1U << 3);
    MSYSTICK_vSetDelay_ms(50);
    return good;
}

u8 HMPU6050_u8Read(f32 A_pf32Gyro[3], f32 A_pf32Accel[3])
{
    u8 b[14];
    if (!MI2C_u8ReadBurst(G_u8Address, ACCEL_XOUT_H, b, 14)) return 0;
    for (u8 i = 0; i < 3; i++)
    {
        A_pf32Accel[i] = (s16)((b[2*i] << 8) | b[2*i + 1]) / PER_G;
        A_pf32Gyro[i]  = (s16)((b[2*i + 8] << 8) | b[2*i + 9]) * RAD_PER_STEP;      /* 6 and 7: temperature */
    }
    /* Only zeros come from one that lost its supply for a moment and now sleeps: gravity is never nothing */
    return A_pf32Accel[0] != 0.0f || A_pf32Accel[1] != 0.0f || A_pf32Accel[2] != 0.0f;
}
