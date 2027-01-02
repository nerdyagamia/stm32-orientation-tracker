/*
 * SPI_int.h
 *
 *  Created on: Sep 1, 2026
 *      Author: Hager Adel
 */

#ifndef MCAL_SPI_SPI_INT_H_
#define MCAL_SPI_SPI_INT_H_
#include "../../LIB/STD_TYPES.h"


void MSPI_vInit(void);

u8 MSPI_u8Transceive(u8 A_u8Data);

/* A whole block without the processor. The data must stay as it is until MSPI_u8Busy() is 0 */
void MSPI_vSendDMA(const u8 *A_pu8Data, u16 A_u16Bytes);
u8 MSPI_u8Busy(void);

/* 1 while the last bit is still on its way: a D/C line must not change before */
u8 MSPI_u8OnTheWire(void);


#endif /* MCAL_SPI_SPI_INT_H_ */
