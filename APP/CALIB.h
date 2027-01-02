#ifndef APP_CALIB_H_
#define APP_CALIB_H_
#include "../LIB/STD_TYPES.h"

/*
 * Calibration of the compass and the accelerometer: turn the board slowly in every direction for half a
 * minute. Iron on the board moves and squeezes the ball that the readings lie on; the calibration
 * finds its middle and its size along each axis. Kept in the last 128 KB sector of the flash.
 */
typedef struct
{
    u32 Magic;
    f32 MagOffset[3], MagScale[3];
    f32 AccelOffset[3], AccelScale[3];
    u32 MagAxis[3];             /* which axis of the compass is X, Y and Z of the board */
    s32 MagSign[3];
    u32 Check;
} CALIB_t;

#define CALIB_SAMPLES       500

typedef enum { CALIB_OK, CALIB_TOO_FEW, CALIB_TURN_MORE, CALIB_DISTURBED } CALIB_Result_t;

void CALIB_vDefaults(CALIB_t *A_pxCal);
u8   CALIB_u8Load(CALIB_t *A_pxCal);            /* 1: there was one in the flash */
u8   CALIB_u8Save(CALIB_t *A_pxCal);            /* stops the chip for about a second */

void CALIB_vBegin(void);
/* Readings as the sensors give them: g and the compass's own unit. Returns how full it is, in percent. */
u8   CALIB_u8Add(const f32 A_pf32Accel[3], const f32 A_pf32Mag[3]);
/* A_u8FindAxes: 1 also finds out how the compass is turned against the accelerometer, for two modules. */
CALIB_Result_t CALIB_xSolve(CALIB_t *A_pxCal, u8 A_u8FindAxes);

void CALIB_vAccel(const CALIB_t *A_pxCal, f32 A_pf32Accel[3]);
void CALIB_vMag(const CALIB_t *A_pxCal, f32 A_pf32Mag[3]);

#endif
