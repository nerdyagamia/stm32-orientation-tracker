#ifndef HAL_HMC5883L_HMC5883L_INT_H_
#define HAL_HMC5883L_HMC5883L_INT_H_
#include "../../LIB/STD_TYPES.h"

/*
 * The compass on a GY-271. Most of those sold as HMC5883L carry a QMC5883L: another chip, at another address and
 * with other registers. The driver asks which one it is and works with both.
 */
typedef enum { COMPASS_NONE, COMPASS_HMC5883L, COMPASS_QMC5883L } HMC5883L_Chip_t;

HMC5883L_Chip_t HHMC5883L_xInit(void);

/* In gauss, on the axes printed on the module. Returns 0 if it failed or the field is too strong to measure. */
u8 HHMC5883L_u8Read(f32 A_pf32Mag[3]);

#endif
