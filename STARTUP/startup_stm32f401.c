/*
 * Startup code for the STM32F401xC (Cortex-M4F).
 *
 * Runs before main(): holds the interrupt vector table, turns on the FPU,
 * copies initialised variables to RAM and clears the rest.
 *
 * Every handler below is a weak alias of Default_Handler. To use an interrupt,
 * define a function with exactly the same name in a driver and it takes over.
 */
#include <stdint.h>

/* Addresses provided by the linker script */
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

extern int main(void);
void Reset_Handler(void);
void Default_Handler(void);

#define SCB_CPACR   (*(volatile uint32_t *)0xE000ED88U)
#define SCB_VTOR    (*(volatile uint32_t *)0xE000ED08U)

#define WEAK_HANDLER(name) \
    void name(void) __attribute__((weak, alias("Default_Handler")))

/* Cortex-M4 exceptions */
WEAK_HANDLER(NMI_Handler);
WEAK_HANDLER(HardFault_Handler);
WEAK_HANDLER(MemManage_Handler);
WEAK_HANDLER(BusFault_Handler);
WEAK_HANDLER(UsageFault_Handler);
WEAK_HANDLER(SVC_Handler);
WEAK_HANDLER(DebugMon_Handler);
WEAK_HANDLER(PendSV_Handler);
WEAK_HANDLER(SysTick_Handler);

/* STM32F401 peripheral interrupts */
WEAK_HANDLER(WWDG_IRQHandler);
WEAK_HANDLER(PVD_IRQHandler);
WEAK_HANDLER(TAMP_STAMP_IRQHandler);
WEAK_HANDLER(RTC_WKUP_IRQHandler);
WEAK_HANDLER(FLASH_IRQHandler);
WEAK_HANDLER(RCC_IRQHandler);
WEAK_HANDLER(EXTI0_IRQHandler);
WEAK_HANDLER(EXTI1_IRQHandler);
WEAK_HANDLER(EXTI2_IRQHandler);
WEAK_HANDLER(EXTI3_IRQHandler);
WEAK_HANDLER(EXTI4_IRQHandler);
WEAK_HANDLER(DMA1_Stream0_IRQHandler);
WEAK_HANDLER(DMA1_Stream1_IRQHandler);
WEAK_HANDLER(DMA1_Stream2_IRQHandler);
WEAK_HANDLER(DMA1_Stream3_IRQHandler);
WEAK_HANDLER(DMA1_Stream4_IRQHandler);
WEAK_HANDLER(DMA1_Stream5_IRQHandler);
WEAK_HANDLER(DMA1_Stream6_IRQHandler);
WEAK_HANDLER(ADC_IRQHandler);
WEAK_HANDLER(EXTI9_5_IRQHandler);
WEAK_HANDLER(TIM1_BRK_TIM9_IRQHandler);
WEAK_HANDLER(TIM1_UP_TIM10_IRQHandler);
WEAK_HANDLER(TIM1_TRG_COM_TIM11_IRQHandler);
WEAK_HANDLER(TIM1_CC_IRQHandler);
WEAK_HANDLER(TIM2_IRQHandler);
WEAK_HANDLER(TIM3_IRQHandler);
WEAK_HANDLER(TIM4_IRQHandler);
WEAK_HANDLER(I2C1_EV_IRQHandler);
WEAK_HANDLER(I2C1_ER_IRQHandler);
WEAK_HANDLER(I2C2_EV_IRQHandler);
WEAK_HANDLER(I2C2_ER_IRQHandler);
WEAK_HANDLER(SPI1_IRQHandler);
WEAK_HANDLER(SPI2_IRQHandler);
WEAK_HANDLER(USART1_IRQHandler);
WEAK_HANDLER(USART2_IRQHandler);
WEAK_HANDLER(EXTI15_10_IRQHandler);
WEAK_HANDLER(RTC_Alarm_IRQHandler);
WEAK_HANDLER(OTG_FS_WKUP_IRQHandler);
WEAK_HANDLER(DMA1_Stream7_IRQHandler);
WEAK_HANDLER(SDIO_IRQHandler);
WEAK_HANDLER(TIM5_IRQHandler);
WEAK_HANDLER(SPI3_IRQHandler);
WEAK_HANDLER(DMA2_Stream0_IRQHandler);
WEAK_HANDLER(DMA2_Stream1_IRQHandler);
WEAK_HANDLER(DMA2_Stream2_IRQHandler);
WEAK_HANDLER(DMA2_Stream3_IRQHandler);
WEAK_HANDLER(DMA2_Stream4_IRQHandler);
WEAK_HANDLER(OTG_FS_IRQHandler);
WEAK_HANDLER(DMA2_Stream5_IRQHandler);
WEAK_HANDLER(DMA2_Stream6_IRQHandler);
WEAK_HANDLER(DMA2_Stream7_IRQHandler);
WEAK_HANDLER(USART6_IRQHandler);
WEAK_HANDLER(I2C3_EV_IRQHandler);
WEAK_HANDLER(I2C3_ER_IRQHandler);
WEAK_HANDLER(FPU_IRQHandler);
WEAK_HANDLER(SPI4_IRQHandler);

#define IRQ(n)  [16 + (n)]

/* The CPU reads this table from the very start of flash */
__attribute__((section(".isr_vector"), used))
void (*const G_vectorTable[16 + 85])(void) =
{
    [0]  = (void (*)(void))&_estack,    /* Initial stack pointer */
    [1]  = Reset_Handler,
    [2]  = NMI_Handler,
    [3]  = HardFault_Handler,
    [4]  = MemManage_Handler,
    [5]  = BusFault_Handler,
    [6]  = UsageFault_Handler,
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,

    IRQ(0)  = WWDG_IRQHandler,
    IRQ(1)  = PVD_IRQHandler,
    IRQ(2)  = TAMP_STAMP_IRQHandler,
    IRQ(3)  = RTC_WKUP_IRQHandler,
    IRQ(4)  = FLASH_IRQHandler,
    IRQ(5)  = RCC_IRQHandler,
    IRQ(6)  = EXTI0_IRQHandler,
    IRQ(7)  = EXTI1_IRQHandler,
    IRQ(8)  = EXTI2_IRQHandler,
    IRQ(9)  = EXTI3_IRQHandler,
    IRQ(10) = EXTI4_IRQHandler,
    IRQ(11) = DMA1_Stream0_IRQHandler,
    IRQ(12) = DMA1_Stream1_IRQHandler,
    IRQ(13) = DMA1_Stream2_IRQHandler,
    IRQ(14) = DMA1_Stream3_IRQHandler,
    IRQ(15) = DMA1_Stream4_IRQHandler,
    IRQ(16) = DMA1_Stream5_IRQHandler,
    IRQ(17) = DMA1_Stream6_IRQHandler,
    IRQ(18) = ADC_IRQHandler,
    IRQ(23) = EXTI9_5_IRQHandler,
    IRQ(24) = TIM1_BRK_TIM9_IRQHandler,
    IRQ(25) = TIM1_UP_TIM10_IRQHandler,
    IRQ(26) = TIM1_TRG_COM_TIM11_IRQHandler,
    IRQ(27) = TIM1_CC_IRQHandler,
    IRQ(28) = TIM2_IRQHandler,
    IRQ(29) = TIM3_IRQHandler,
    IRQ(30) = TIM4_IRQHandler,
    IRQ(31) = I2C1_EV_IRQHandler,
    IRQ(32) = I2C1_ER_IRQHandler,
    IRQ(33) = I2C2_EV_IRQHandler,
    IRQ(34) = I2C2_ER_IRQHandler,
    IRQ(35) = SPI1_IRQHandler,
    IRQ(36) = SPI2_IRQHandler,
    IRQ(37) = USART1_IRQHandler,
    IRQ(38) = USART2_IRQHandler,
    IRQ(40) = EXTI15_10_IRQHandler,
    IRQ(41) = RTC_Alarm_IRQHandler,
    IRQ(42) = OTG_FS_WKUP_IRQHandler,
    IRQ(47) = DMA1_Stream7_IRQHandler,
    IRQ(49) = SDIO_IRQHandler,
    IRQ(50) = TIM5_IRQHandler,
    IRQ(51) = SPI3_IRQHandler,
    IRQ(56) = DMA2_Stream0_IRQHandler,
    IRQ(57) = DMA2_Stream1_IRQHandler,
    IRQ(58) = DMA2_Stream2_IRQHandler,
    IRQ(59) = DMA2_Stream3_IRQHandler,
    IRQ(60) = DMA2_Stream4_IRQHandler,
    IRQ(67) = OTG_FS_IRQHandler,
    IRQ(68) = DMA2_Stream5_IRQHandler,
    IRQ(69) = DMA2_Stream6_IRQHandler,
    IRQ(70) = DMA2_Stream7_IRQHandler,
    IRQ(71) = USART6_IRQHandler,
    IRQ(72) = I2C3_EV_IRQHandler,
    IRQ(73) = I2C3_ER_IRQHandler,
    IRQ(81) = FPU_IRQHandler,
    IRQ(84) = SPI4_IRQHandler,
};

void Reset_Handler(void)
{
    /* Allow access to the FPU (coprocessors 10 and 11) before any float code */
    SCB_CPACR |= (0xFU << 20);
    __asm volatile ("dsb\n isb");

    SCB_VTOR = (uint32_t)G_vectorTable;

    /* Copy initialised variables from flash to RAM */
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata; )
    {
        *dst++ = *src++;
    }

    /* Clear uninitialised variables */
    for (uint32_t *dst = &_sbss; dst < &_ebss; )
    {
        *dst++ = 0;
    }

    main();

    while (1);
}

/* An interrupt without its own handler, or a crash, ends up here */
void Default_Handler(void)
{
    while (1);
}
