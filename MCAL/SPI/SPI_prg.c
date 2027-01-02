/*
 * SPI_prg.c
 *
 *  Created on: Sep 1, 2026
 *      Author: Hager Adel
 */



#include "../../LIB/STD_TYPES.h"
#include "../../LIB/BIT_MATH.h"

#include "SPI_int.h"
#include "SPI_prv.h"
#include "../DMA/DMA_int.h"

/* RM0368 table 28: SPI1_TX is channel 3 of stream 3 */
#define SPI1_TX_STREAM	3
#define SPI1_TX_CHANNEL	3

static u8 G_u8Sending;


void MSPI_vInit(void)
{
	//SW slave
		SET_BIT(SPI1->CR1 , SSM);
	//Master
		SET_BIT(SPI1->CR1, SSI);
	// data
		CLR_BIT(SPI1->CR1, DFF);
	// MSB
		CLR_BIT(SPI1->CR1,LSBFIRST);

	// SELECT MASTER
		SET_BIT(SPI1->CR1, MSTR);

	//POLARITY
		CLR_BIT(SPI1->CR1,CPOL);
		CLR_BIT(SPI1->CR1,CPHA);

	// Baud rate prescaler: fPCLK/8 = 10.5 MHz. The ST7735 takes up to 15 MHz
		SPI1->CR1 &= ~(0x7U << 3);
		SPI1->CR1 |= (0x2U << 3);

		//ENable spi
		SET_BIT(SPI1->CR1, SPE);
}



u8 MSPI_u8Transceive(u8 A_u8Data)
{
	while(!GET_BIT(SPI1->SR, TXE));
	SPI1->DR =A_u8Data;

	while(!GET_BIT(SPI1->SR, RXNE));
	return SPI1->DR;

}

/* Hand a block over to the DMA and go on at once. Done: when MSPI_u8Busy() is 0 */
void MSPI_vSendDMA(const u8 *A_pu8Data, u16 A_u16Bytes)
{
	MDMA2_vInit(SPI1_TX_STREAM);
	MDMA2_vSetStreamCfg(SPI1_TX_STREAM, SPI1_TX_CHANNEL, (u32 *)A_pu8Data, (u32 *)&SPI1->DR, Byte, Byte,
						A_u16Bytes, FIFO_FULL, MemToPeriph, 0, 1);
	SET_BIT(SPI1->CR2, TXDMAEN);
	MDMA2_vEnableStream(SPI1_TX_STREAM);
	G_u8Sending = 1;
}

u8 MSPI_u8Busy(void)
{
	if(!G_u8Sending) return 0;
	if(!MDMA2_u8Done(SPI1_TX_STREAM) || !GET_BIT(SPI1->SR, TXE) || GET_BIT(SPI1->SR, BSY)) return 1;

	/* Nobody read what came in meanwhile: clear that, or the next single byte would read it */
	CLR_BIT(SPI1->CR2, TXDMAEN);
	(void)SPI1->DR;
	(void)SPI1->SR;
	G_u8Sending = 0;
	return 0;
}

u8 MSPI_u8OnTheWire(void)
{
	return GET_BIT(SPI1->SR, BSY);
}
