#include "../../MCAL/I2C/I2C_int.h"
#include "../../MCAL/SYSTICK/SYSTICK_int.h"
#include "HMC5883L_int.h"

#define HMC_ADDRESS     0x1E
#define HMC_PER_GAUSS   1090.0f
#define QMC_ADDRESS     0x0D
#define QMC_PER_GAUSS   3000.0f

static HMC5883L_Chip_t G_xChip;

HMC5883L_Chip_t HHMC5883L_xInit(void)
{
    u8 id[3];
    G_xChip = COMPASS_NONE;
    if (MI2C_u8ReadBurst(HMC_ADDRESS, 0x0A, id, 3) && id[0] == 'H' && id[1] == '4' && id[2] == '3')
    {
        if (MI2C_u8WriteRegister(HMC_ADDRESS, 0x00, 0x78)           /* mean of 8, 75 times a second */
            && MI2C_u8WriteRegister(HMC_ADDRESS, 0x01, 0x20)        /* +-1.3 gauss */
            && MI2C_u8WriteRegister(HMC_ADDRESS, 0x02, 0x00))       /* all the time */
            G_xChip = COMPASS_HMC5883L;
    }
    else if (MI2C_u8WriteRegister(QMC_ADDRESS, 0x0B, 0x01)          /* as its data sheet recommends */
             && MI2C_u8WriteRegister(QMC_ADDRESS, 0x09, 0x1D))      /* mean of 512, +-8 gauss, 200 Hz, all the time */
    {
        G_xChip = COMPASS_QMC5883L;
    }
    MSYSTICK_vSetDelay_ms(20);
    return G_xChip;
}

u8 HHMC5883L_u8Read(f32 A_pf32Mag[3])
{
    u8 b[7];
    if (G_xChip == COMPASS_HMC5883L)
    {
        static const u8 ORDER[3] = {0, 2, 1};                       /* it sends X, Z, Y, the high byte first */
        if (!MI2C_u8ReadBurst(HMC_ADDRESS, 0x03, b, 6)) return 0;
        for (u8 i = 0; i < 3; i++)
        {
            s16 v = (s16)((b[2*i] << 8) | b[2*i + 1]);
            if (v == -4096) return 0;                               /* too strong for the range */
            A_pf32Mag[ORDER[i]] = v / HMC_PER_GAUSS;
        }
        return 1;
    }
    if (G_xChip == COMPASS_QMC5883L)
    {
        if (!MI2C_u8ReadBurst(QMC_ADDRESS, 0x00, b, 7)) return 0;   /* X, Y, Z, the low byte first; the status */
        if (b[6] & 0x02) return 0;                                  /* too strong for the range */
        if (!(b[0] | b[1] | b[2] | b[3] | b[4] | b[5])) return 0;   /* it lost its supply for a moment and stands still */
        for (u8 i = 0; i < 3; i++) A_pf32Mag[i] = (s16)((b[2*i + 1] << 8) | b[2*i]) / QMC_PER_GAUSS;
        return 1;
    }
    return 0;
}
