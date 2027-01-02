#ifndef APP_FUSION_H_
#define APP_FUSION_H_
#include "../LIB/STD_TYPES.h"

/*
 * Orientation from a gyroscope, an accelerometer and a compass.
 *
 * Axes of the board: X ahead, Y left, Z up. Angles in degrees, as ROS counts them (REP 103):
 *   yaw   0 = X points to magnetic north, positive = turned left (anticlockwise from above), -180..180
 *   pitch positive = nose down
 *   roll  positive = right side down
 *
 * Unlike a Madgwick filter, the compass corrects yaw only. A magnet near the board can then never
 * tilt roll or pitch, and it is ignored altogether while the field does not look like the earth's.
 */
typedef struct
{
    f32 Roll, Pitch, Yaw;
    f32 YawRate;            /* degrees a second */
    u8  MagUsed;            /* 1: the compass is trusted now */
    u8  AtRest;             /* 1: lies still, the gyroscope's drift is being learnt */
} FUSION_Angles_t;

void FUSION_vInit(f32 A_f32RateHz);

/* A_pf32Gyro in rad/s, A_pf32Accel in g, both at the rate given above. */
void FUSION_vMotion(const f32 A_pf32Gyro[3], const f32 A_pf32Accel[3]);

/* A_pf32Mag in any unit, on the same axes, calibrated. Call it when a new reading is there. */
void FUSION_vMag(const f32 A_pf32Mag[3]);

void FUSION_vGet(FUSION_Angles_t *A_pxAngles);

/* Forget the field that was learnt, after a new calibration. */
void FUSION_vForgetField(void);

#endif
