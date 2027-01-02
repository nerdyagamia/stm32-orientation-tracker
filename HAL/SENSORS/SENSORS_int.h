#ifndef HAL_SENSORS_SENSORS_INT_H_
#define HAL_SENSORS_SENSORS_INT_H_
#include "../../LIB/STD_TYPES.h"

/*
 * All that the program knows of its sensors. The project for the ICM-20948 and the one for the MPU-6050 with the
 * HMC5883L differ only behind this file, so that what is compared is the sensors and nothing else.
 */
#define SENSORS_MOTION      1U      /* bits of what HSENSORS_u8Init() found */
#define SENSORS_COMPASS     2U

u8 HSENSORS_u8Init(void);
const char *HSENSORS_pcName(void);              /* at most 21 letters, for the screen */

u8 HSENSORS_u8ReadMotion(f32 A_pf32Gyro[3], f32 A_pf32Accel[3]);     /* rad/s and g */
u8 HSENSORS_u8ReadCompass(f32 A_pf32Mag[3]);                         /* gauss */

/* 1: the compass is a module of its own, so the calibration has to find out how it is mounted */
u8 HSENSORS_u8CompassApart(void);

#endif
