#ifndef HAL_MPU6050_MPU6050_INT_H_
#define HAL_MPU6050_MPU6050_INT_H_
#include "../../LIB/STD_TYPES.h"

/* 200 readings a second, filtered at about 42 Hz, +-2000 deg/s and +-4 g.
 * A quick turn of the hand is faster than 500 deg/s, and what is cut off is missing in yaw afterwards.
 * Returns 0 where no sensor answers. */
u8 HMPU6050_u8Init(void);

/* Gyroscope in rad/s and accelerometer in g, on the axes printed on the module. Returns 0 if it failed. */
u8 HMPU6050_u8Read(f32 A_pf32Gyro[3], f32 A_pf32Accel[3]);

#endif
