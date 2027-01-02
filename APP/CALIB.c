#include <math.h>
#include "CALIB.h"
#include "../MCAL/FLASH/FLASH_int.h"

#define MAGIC   0x41594157UL

static f32 G_f32Accel[CALIB_SAMPLES][3], G_f32Mag[CALIB_SAMPLES][3];
static u16 G_u16Count;

void CALIB_vDefaults(CALIB_t *c)
{
    c->Magic = MAGIC;
    for (u8 i = 0; i < 3; i++)
    {
        c->MagOffset[i] = c->AccelOffset[i] = 0.0f;
        c->MagScale[i] = c->AccelScale[i] = 1.0f;
        c->MagAxis[i] = i;
        c->MagSign[i] = 1;
    }
}

static u32 check(const CALIB_t *c)
{
    typedef u32 __attribute__((may_alias)) word_t;
    const word_t *w = (const word_t *)c;
    u32 sum = 0x1D0F1D0FUL;
    for (u32 i = 0; i < sizeof(CALIB_t) / 4 - 1; i++) sum = ((sum << 5) | (sum >> 27)) ^ w[i];
    return sum;
}

u8 CALIB_u8Load(CALIB_t *c)
{
    MFLASH_vRead(c, sizeof(CALIB_t));
    if (c->Magic == MAGIC && c->Check == check(c)) return 1;
    CALIB_vDefaults(c);
    return 0;
}

u8 CALIB_u8Save(CALIB_t *c)
{
    c->Check = check(c);
    return MFLASH_u8Write(c, sizeof(CALIB_t));
}

void CALIB_vBegin(void) { G_u16Count = 0; }

u8 CALIB_u8Add(const f32 a[3], const f32 m[3])
{
    /* Only a new direction tells something new */
    if (G_u16Count)
    {
        const f32 *b = G_f32Accel[G_u16Count - 1], *n = G_f32Mag[G_u16Count - 1];
        f32 moved = fabsf(a[0]-b[0]) + fabsf(a[1]-b[1]) + fabsf(a[2]-b[2]);
        f32 size = fabsf(m[0]) + fabsf(m[1]) + fabsf(m[2]);
        f32 changed = fabsf(m[0]-n[0]) + fabsf(m[1]-n[1]) + fabsf(m[2]-n[2]);
        if (moved < 0.06f && changed < 0.06f * size) return (u8)(100u * G_u16Count / CALIB_SAMPLES);
    }
    if (G_u16Count < CALIB_SAMPLES)
    {
        for (u8 i = 0; i < 3; i++) { G_f32Accel[G_u16Count][i] = a[i]; G_f32Mag[G_u16Count][i] = m[i]; }
        G_u16Count++;
    }
    return (u8)(100u * G_u16Count / CALIB_SAMPLES);
}

/* a x2 + b y2 + c z2 + d x + e y + f z = 1, by least squares. Returns 0 where the readings do not say. */
static u8 ellipsoid(f32 (*v)[3], f32 offset[3], f32 scale[3], f32 *radius)
{
    f64 A[6][7] = {{0}};
    f32 unit = 0.0f, middle[3];
    /* From about its middle: iron stronger than the field puts zero outside the ball, where "= 1" has no answer */
    for (u8 i = 0; i < 3; i++)
    {
        f32 low = v[0][i], high = v[0][i];
        for (u16 n = 1; n < G_u16Count; n++)
        {
            if (v[n][i] < low) low = v[n][i];
            if (v[n][i] > high) high = v[n][i];
        }
        middle[i] = 0.5f * (low + high);
        if (0.5f * (high - low) > unit) unit = 0.5f * (high - low);
    }
    if (unit <= 0.0f) return 0;
    for (u16 n = 0; n < G_u16Count; n++)
    {
        f64 x = (v[n][0] - middle[0]) / unit, y = (v[n][1] - middle[1]) / unit, z = (v[n][2] - middle[2]) / unit;
        f64 row[7] = {x*x, y*y, z*z, x, y, z, 1.0};
        for (u8 i = 0; i < 6; i++)
            for (u8 j = 0; j < 7; j++) A[i][j] += row[i] * row[j];
    }
    for (u8 i = 0; i < 6; i++)                          /* elimination with the largest pivot */
    {
        u8 best = i;
        for (u8 r = i + 1; r < 6; r++) if (fabs(A[r][i]) > fabs(A[best][i])) best = r;
        if (fabs(A[best][i]) < 1e-7 * G_u16Count) return 0;
        for (u8 j = 0; j < 7; j++) { f64 t = A[i][j]; A[i][j] = A[best][j]; A[best][j] = t; }
        for (u8 r = 0; r < 6; r++)
        {
            if (r == i) continue;
            f64 f = A[r][i] / A[i][i];
            for (u8 j = i; j < 7; j++) A[r][j] -= f * A[i][j];
        }
    }
    f64 p[6], whole = 1.0;
    for (u8 i = 0; i < 6; i++) p[i] = A[i][6] / A[i][i];
    for (u8 i = 0; i < 3; i++)
    {
        if (p[i] <= 0.0) return 0;
        whole += p[i + 3] * p[i + 3] / (4.0 * p[i]);
    }
    f32 size[3], mean = 1.0f;
    for (u8 i = 0; i < 3; i++)
    {
        offset[i] = (f32)(-p[i + 3] / (2.0 * p[i])) * unit + middle[i];
        size[i] = sqrtf((f32)(whole / p[i])) * unit;
        mean *= size[i];
    }
    mean = cbrtf(mean);
    for (u8 i = 0; i < 3; i++) scale[i] = mean / size[i];
    *radius = mean;
    return 1;
}

/* How far the readings are from a ball after that, as a part of its size; and whether they go round it. */
static f32 error_of(f32 (*v)[3], const f32 offset[3], const f32 scale[3], f32 radius, u8 *round)
{
    f32 sum = 0.0f, low[3] = {1, 1, 1}, high[3] = {-1, -1, -1};
    for (u16 n = 0; n < G_u16Count; n++)
    {
        f32 s = 0.0f;
        for (u8 i = 0; i < 3; i++)
        {
            f32 x = (v[n][i] - offset[i]) * scale[i] / radius;
            s += x * x;
            if (x < low[i]) low[i] = x;
            if (x > high[i]) high[i] = x;
        }
        s = sqrtf(s) - 1.0f;
        sum += s * s;
    }
    *round = 1;
    for (u8 i = 0; i < 3; i++) if (low[i] > -0.6f || high[i] < 0.6f) *round = 0;
    return sqrtf(sum / G_u16Count);
}

/* The field keeps its angle to gravity however the board is held, but only if both are seen on the same
   axes. So of the 24 ways in which the compass can be turned, the one is right where it changes least. */
static void find_axes(CALIB_t *c)
{
    static const u8 ORDER[6][3] = {{0,1,2}, {1,2,0}, {2,0,1}, {0,2,1}, {2,1,0}, {1,0,2}};
    f32 best = 1e30f;
    for (u8 o = 0; o < 6; o++)
        for (u8 signs = 0; signs < 8; signs++)
        {
            u8 minus = (signs & 1) + (signs >> 1 & 1) + (signs >> 2 & 1);
            if ((minus + (o > 2)) & 1) continue;        /* a mirror image, no turn */
            f32 mean = 0.0f, square = 0.0f;
            for (u16 n = 0; n < G_u16Count; n++)
            {
                f32 dot = 0.0f;
                for (u8 i = 0; i < 3; i++)
                {
                    u8 k = ORDER[o][i];
                    f32 m = (G_f32Mag[n][k] - c->MagOffset[k]) * c->MagScale[k];
                    f32 a = (G_f32Accel[n][i] - c->AccelOffset[i]) * c->AccelScale[i];
                    dot += (signs >> i & 1) ? -m * a : m * a;
                }
                mean += dot; square += dot * dot;
            }
            mean /= G_u16Count;
            square = square / G_u16Count - mean * mean;
            if (square < best)
            {
                best = square;
                for (u8 i = 0; i < 3; i++) { c->MagAxis[i] = ORDER[o][i]; c->MagSign[i] = (signs >> i & 1) ? -1 : 1; }
            }
        }
}

CALIB_Result_t CALIB_xSolve(CALIB_t *A_pxCal, u8 A_u8FindAxes)
{
    CALIB_t c;
    f32 radius;
    u8 round;
    CALIB_vDefaults(&c);
    if (!A_u8FindAxes)
        for (u8 i = 0; i < 3; i++) { c.MagAxis[i] = A_pxCal->MagAxis[i]; c.MagSign[i] = A_pxCal->MagSign[i]; }
    if (G_u16Count < CALIB_SAMPLES / 2) return CALIB_TOO_FEW;
    if (!ellipsoid(G_f32Mag, c.MagOffset, c.MagScale, &radius)) return CALIB_TURN_MORE;
    f32 wrong = error_of(G_f32Mag, c.MagOffset, c.MagScale, radius, &round);
    if (!round) return CALIB_TURN_MORE;
    if (wrong > 0.08f) return CALIB_DISTURBED;

    /* The accelerometer as well, if it was turned calmly enough to feel only gravity */
    f32 offset[3], scale[3];
    if (ellipsoid(G_f32Accel, offset, scale, &radius)
        && error_of(G_f32Accel, offset, scale, radius, &round) < 0.04f && round && fabsf(radius - 1.0f) < 0.1f)
        for (u8 i = 0; i < 3; i++) { c.AccelOffset[i] = offset[i]; c.AccelScale[i] = scale[i] / radius; }
    if (A_u8FindAxes) find_axes(&c);
    *A_pxCal = c;
    return CALIB_OK;
}

void CALIB_vAccel(const CALIB_t *c, f32 a[3])
{
    for (u8 i = 0; i < 3; i++) a[i] = (a[i] - c->AccelOffset[i]) * c->AccelScale[i];
}

void CALIB_vMag(const CALIB_t *c, f32 m[3])
{
    f32 v[3];
    for (u8 i = 0; i < 3; i++) v[i] = (m[i] - c->MagOffset[i]) * c->MagScale[i];
    for (u8 i = 0; i < 3; i++) m[i] = c->MagSign[i] < 0 ? -v[c->MagAxis[i]] : v[c->MagAxis[i]];
}
