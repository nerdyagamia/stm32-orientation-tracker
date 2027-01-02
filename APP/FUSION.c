/*
 * The structure follows VQF (D. Laidig, T. Seel: "VQF: Highly Accurate IMU Orientation Estimation with
 * Bias Estimation and Magnetic Disturbance Rejection", 2023), written anew and made smaller:
 *
 *   1. The gyroscope alone turns G_f32Gyr. It is smooth but drifts.
 *   2. The accelerometer is averaged in that slowly drifting frame, where being shaken cancels out and
 *      only gravity is left. That gives G_f32Tilt, which makes the result level.
 *   3. The compass, seen from the levelled frame, turns G_f32Heading, one angle about the vertical.
 *   4. While the board lies still, whatever the gyroscope says is its drift.
 */
#include <math.h>
#include "FUSION.h"

#define RAD_TO_DEG          57.2957795f
#define PI_F                3.14159265f

#define TAU_ACCEL           2.0f        /* s: the accelerometer is averaged over about this long */
#define TAU_MAG             4.0f        /* s: how slowly the compass pulls yaw */
#define WRONG               0.17f       /* rad (10 deg): the compass says so for WRONG_TIME, so yaw goes there at once */
#define WRONG_TIME          2.0f        /* s: after a start in motion, or a turn too fast for the gyroscope */
#define TAU_FIELD           20.0f       /* s: how slowly the usual field is learnt */

#define REST_GYRO           0.035f      /* rad/s (2 deg/s): less change than this is no turning */
#define REST_ACCEL          0.04f       /* g */
#define REST_TIME           1.5f        /* s it must last */
#define TAU_REST            0.5f        /* s: average that a reading is compared with */
#define TAU_BIAS            1.5f        /* s: how fast the drift is learnt at rest */
#define BIAS_MOST           0.36f       /* rad/s (20 deg/s, what the MPU-6050 may have): more is turning, not drift */
#define ODD_TIME            5.0f        /* s: lying still, but with another drift than was learnt, until that is believed */
#define DRIFT_GAIN          0.01f       /* 1/s2: drift about the vertical learnt from the compass */

#define FIELD_STRENGTH      0.12f       /* part by which the strength may differ */
#define FIELD_DIP           0.14f       /* rad (8 deg): and its angle to the ground */
#define FIELD_NEW           8.0f        /* s a different but steady field must last to be the new usual one */

static f32 G_f32Dt, G_f32Time, G_f32MagTime;
static f32 G_f32Gyr[4], G_f32Tilt[4];           /* w, x, y, z */
static f32 G_f32Heading, G_f32Bias[3], G_f32Rate;
static f32 G_f32Gravity[3], G_f32SinceMag, G_f32OddTime;
static u8  G_u8DriftKnown;
static f32 G_f32GyroMean[3], G_f32AccelMean[3], G_f32RestTime;
static f32 G_f32Strength, G_f32Dip, G_f32NewStrength, G_f32NewDip, G_f32NewTime, G_f32Trusted, G_f32Wrong;
static u8  G_u8MagUsed;

static void multiply(const f32 a[4], const f32 b[4], f32 out[4])
{
    f32 w = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    f32 x = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    f32 y = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    f32 z = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    f32 n = 1.0f / sqrtf(w*w + x*x + y*y + z*z);
    out[0] = w * n; out[1] = x * n; out[2] = y * n; out[3] = z * n;
}

static void rotate(const f32 q[4], const f32 v[3], f32 out[3])
{
    f32 tx = 2.0f * (q[2]*v[2] - q[3]*v[1]);
    f32 ty = 2.0f * (q[3]*v[0] - q[1]*v[2]);
    f32 tz = 2.0f * (q[1]*v[1] - q[2]*v[0]);
    f32 x = v[0] + q[0]*tx + q[2]*tz - q[3]*ty;
    f32 y = v[1] + q[0]*ty + q[3]*tx - q[1]*tz;
    f32 z = v[2] + q[0]*tz + q[1]*ty - q[2]*tx;
    out[0] = x; out[1] = y; out[2] = z;
}

static f32 length(const f32 v[3]) { return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); }

static f32 wrap(f32 a)
{
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

/* The share of a new value in an average over tau, which starts as the plain mean of what there is. */
static f32 share(f32 dt, f32 tau, f32 since)
{
    f32 steady = dt / (tau + dt), early = dt / (since + dt);
    return early > steady ? early : steady;
}

void FUSION_vInit(f32 A_f32RateHz)
{
    G_f32Dt = 1.0f / A_f32RateHz;
    G_f32Time = G_f32MagTime = G_f32Heading = G_f32Rate = G_f32RestTime = 0.0f;
    for (u8 i = 0; i < 4; i++) G_f32Gyr[i] = G_f32Tilt[i] = (i == 0) ? 1.0f : 0.0f;
    for (u8 i = 0; i < 3; i++) G_f32Bias[i] = G_f32Gravity[i] = G_f32GyroMean[i] = G_f32AccelMean[i] = 0.0f;
    G_f32SinceMag = G_f32OddTime = 0.0f;
    G_u8DriftKnown = 0;
    FUSION_vForgetField();
}

void FUSION_vForgetField(void)
{
    G_f32Strength = G_f32Dip = G_f32NewStrength = G_f32NewDip = G_f32NewTime = G_f32Trusted = G_f32Wrong = 0.0f;
    G_f32MagTime = 0.0f;                        /* yaw then goes to the compass at once */
    G_u8MagUsed = 0;
}

static void learn_drift(const f32 gyro[3], const f32 accel[3])
{
    u8 still = 1, odd = 0;
    f32 k = share(G_f32Dt, TAU_REST, G_f32Time);
    for (u8 i = 0; i < 3; i++)
    {
        G_f32GyroMean[i]  += k * (gyro[i]  - G_f32GyroMean[i]);
        G_f32AccelMean[i] += k * (accel[i] - G_f32AccelMean[i]);
        if (fabsf(gyro[i]  - G_f32GyroMean[i])  > REST_GYRO)  still = 0;
        if (fabsf(accel[i] - G_f32AccelMean[i]) > REST_ACCEL) still = 0;
        if (fabsf(G_f32GyroMean[i]) > BIAS_MOST)              still = 0;
        /* Slow and even turning looks like drift: once the drift is known, it must be near that. */
        if (G_u8DriftKnown && fabsf(G_f32GyroMean[i] - G_f32Bias[i]) > REST_GYRO) odd = 1;
    }
    /* ... unless it stays so: warmth has changed the drift, or the first one was wrong */
    G_f32OddTime = (still && odd) ? G_f32OddTime + G_f32Dt : 0.0f;
    if (odd && G_f32OddTime < ODD_TIME) still = 0;
    G_f32RestTime = still ? G_f32RestTime + G_f32Dt : 0.0f;
    if (G_f32RestTime < ((G_f32Time < 4.0f) ? 0.5f : REST_TIME)) return;

    if (G_f32RestTime > 3.0f * TAU_BIAS) G_u8DriftKnown = 1;
    k = (G_f32Time < 4.0f) ? 0.05f : G_f32Dt / TAU_BIAS;
    for (u8 i = 0; i < 3; i++) G_f32Bias[i] += k * (G_f32GyroMean[i] - G_f32Bias[i]);
}

void FUSION_vMotion(const f32 A_pf32Gyro[3], const f32 A_pf32Accel[3])
{
    learn_drift(A_pf32Gyro, A_pf32Accel);

    /* 1. The gyroscope */
    f32 w[3], turn[4], angle, s;
    for (u8 i = 0; i < 3; i++) w[i] = A_pf32Gyro[i] - G_f32Bias[i];
    angle = length(w) * G_f32Dt;
    s = (angle > 1e-6f) ? sinf(0.5f * angle) / angle * G_f32Dt : 0.5f * G_f32Dt;
    turn[0] = cosf(0.5f * angle);
    for (u8 i = 0; i < 3; i++) turn[i + 1] = w[i] * s;
    multiply(G_f32Gyr, turn, G_f32Gyr);

    /* 2. Gravity, averaged where it stands still */
    f32 a[3], g[3];
    f32 k = share(G_f32Dt, TAU_ACCEL, G_f32Time);
    rotate(G_f32Gyr, A_pf32Accel, a);
    for (u8 i = 0; i < 3; i++) G_f32Gravity[i] += k * (a[i] - G_f32Gravity[i]);
    rotate(G_f32Tilt, G_f32Gravity, g);
    f32 n = length(g);
    if (n > 0.3f)
    {
        f32 x = g[0] / n, y = g[1] / n, z = g[2] / n, fix[4];
        if (z > -0.999f)
        {
            fix[0] = sqrtf(0.5f * (z + 1.0f));
            fix[1] = 0.5f * y / fix[0];
            fix[2] = -0.5f * x / fix[0];
            fix[3] = 0.0f;
        }
        else
        {
            fix[0] = 0.0f; fix[1] = 1.0f; fix[2] = fix[3] = 0.0f;       /* upside down: half a turn */
        }
        multiply(fix, G_f32Tilt, G_f32Tilt);
    }

    f32 level[4], up[3];
    multiply(G_f32Tilt, G_f32Gyr, level);
    rotate(level, w, up);
    G_f32Rate = up[2];
    /* They only have to reach the times above. Without an end they would stop counting evenly after some hours. */
    if (G_f32Time < 1000.0f) G_f32Time += G_f32Dt;
    if (G_f32NewTime < 1000.0f) G_f32NewTime += G_f32Dt;
    if (G_f32MagTime < 1000.0f) G_f32MagTime += G_f32Dt;
    if (G_f32SinceMag < 1.0f) G_f32SinceMag += G_f32Dt;
}

static u8 near(f32 strength, f32 dip, f32 usual, f32 usual_dip)
{
    return fabsf(strength - usual) < FIELD_STRENGTH * usual && fabsf(dip - usual_dip) < FIELD_DIP;
}

void FUSION_vMag(const f32 A_pf32Mag[3])
{
    f32 level[4], m[3];
    f32 strength = length(A_pf32Mag);
    f32 dt = G_f32SinceMag;                     /* since the reading before */
    G_f32SinceMag = 0.0f;
    if (dt <= 0.0f || dt > 0.5f) dt = G_f32Dt;
    if (strength < 1e-6f || G_f32Time < 0.3f) { G_u8MagUsed = 0; return; }

    multiply(G_f32Tilt, G_f32Gyr, level);
    rotate(level, A_pf32Mag, m);
    f32 flat = sqrtf(m[0]*m[0] + m[1]*m[1]);
    f32 dip = atan2f(-m[2], flat);

    /* Is this the field of the earth, as it is here? */
    if (G_f32Strength == 0.0f)
    {
        G_f32Strength = strength; G_f32Dip = dip; G_f32MagTime = 0.0f;
    }
    if (near(strength, dip, G_f32Strength, G_f32Dip))
    {
        f32 k = share(dt, TAU_FIELD, G_f32Trusted);
        G_f32Strength += k * (strength - G_f32Strength);
        G_f32Dip += k * (dip - G_f32Dip);
        G_f32Trusted += dt;
        G_f32NewTime = 0.0f;
        G_f32NewStrength = 0.0f;
        G_u8MagUsed = 1;
    }
    else
    {
        G_u8MagUsed = 0;
        if (G_f32NewStrength == 0.0f || !near(strength, dip, G_f32NewStrength, G_f32NewDip))
        {
            G_f32NewStrength = strength; G_f32NewDip = dip; G_f32NewTime = 0.0f;
        }
        else if (G_f32NewTime > FIELD_NEW)      /* it stays: another room, or the first one was wrong */
        {
            G_f32Strength = strength; G_f32Dip = dip; G_f32Trusted = 0.0f;
        }
        return;
    }
    if (flat < 0.05f * strength) { G_u8MagUsed = 0; return; }           /* near the poles */

    /* 3. North is where the level part of the field points */
    f32 off = wrap(-atan2f(m[1], m[0]) - G_f32Heading);
    G_f32Wrong = (fabsf(off) > WRONG) ? G_f32Wrong + dt : 0.0f;
    if (G_f32Wrong > WRONG_TIME) { G_f32MagTime = 0.0f; G_f32Wrong = 0.0f; }
    G_f32Heading = wrap(G_f32Heading + share(dt, TAU_MAG, G_f32MagTime) * off);

    /* What the compass keeps having to correct is drift about the vertical */
    if (G_f32MagTime > 3.0f * TAU_MAG && fabsf(off) < 0.35f)
    {
        f32 up[3] = {0.0f, 0.0f, 1.0f}, back[4] = {level[0], -level[1], -level[2], -level[3]}, axis[3];
        rotate(back, up, axis);
        for (u8 i = 0; i < 3; i++) G_f32Bias[i] -= DRIFT_GAIN * dt * off * axis[i];
    }
}

void FUSION_vGet(FUSION_Angles_t *A_pxAngles)
{
    f32 q[4], turn[4] = {cosf(0.5f * G_f32Heading), 0.0f, 0.0f, sinf(0.5f * G_f32Heading)};
    multiply(G_f32Tilt, G_f32Gyr, q);
    multiply(turn, q, q);
    f32 s = 2.0f * (q[0]*q[2] - q[3]*q[1]);
    s = s > 1.0f ? 1.0f : s < -1.0f ? -1.0f : s;
    A_pxAngles->Roll  = RAD_TO_DEG * atan2f(2.0f * (q[0]*q[1] + q[2]*q[3]), 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]));
    A_pxAngles->Pitch = RAD_TO_DEG * asinf(s);
    A_pxAngles->Yaw   = RAD_TO_DEG * atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    A_pxAngles->YawRate = RAD_TO_DEG * G_f32Rate;
    A_pxAngles->MagUsed = G_u8MagUsed;
    A_pxAngles->AtRest  = G_f32RestTime > REST_TIME;
}
