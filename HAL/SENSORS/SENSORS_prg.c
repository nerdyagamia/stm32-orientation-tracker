#include "SENSORS_int.h"
#include "../MPU6050/MPU6050_int.h"
#include "../HMC5883L/HMC5883L_int.h"

static HMC5883L_Chip_t G_xCompass;

u8 HSENSORS_u8Init(void)
{
    u8 found = HMPU6050_u8Init() ? SENSORS_MOTION : 0;
    G_xCompass = HHMC5883L_xInit();
    return found | (G_xCompass == COMPASS_NONE ? 0 : SENSORS_COMPASS);
}

const char *HSENSORS_pcName(void)
{
    return G_xCompass == COMPASS_QMC5883L ? "MPU6050 + QMC5883L" : "MPU6050 + HMC5883L";
}

u8 HSENSORS_u8ReadMotion(f32 A_pf32Gyro[3], f32 A_pf32Accel[3]) { return HMPU6050_u8Read(A_pf32Gyro, A_pf32Accel); }
u8 HSENSORS_u8ReadCompass(f32 A_pf32Mag[3]) { return HHMC5883L_u8Read(A_pf32Mag); }
u8 HSENSORS_u8CompassApart(void) { return 1; }
