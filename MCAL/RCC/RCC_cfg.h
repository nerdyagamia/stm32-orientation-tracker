#ifndef RCC_CFG_H_
#define RCC_CFG_H_

/* PLL_CLK: 84 MHz from the 25 MHz crystal of the Black Pill, the fastest the STM32F401 goes.
 * AHB and APB2 run at 84 MHz, APB1 at 42 MHz, its timers at 84 MHz. */
#define RCC_SYS_CLK	PLL_CLK

#define HSE_BYPASS	MECHANICAL_CLK

#endif /* RCC_CFG_H_ */
