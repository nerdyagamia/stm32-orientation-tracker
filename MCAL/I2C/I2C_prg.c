#include "../../LIB/STD_TYPES.h"
#include "../../LIB/BIT_MATH.h"
#include "../GPIO/GPIO_int.h" // Add this to access GPIO drivers
#include "I2C_int.h"
#include "I2C_prv.h"
#include "I2C_cfg.h"

#define I2C_TIMEOUT  10000UL

/* Internal helper to recover the I2C peripheral if a wire glitches */
static void MI2C_vBusRecover(void)
{
    /* 1. Disable I2C Peripheral */
    CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_PE);

    /* 2. Temporarily hijack PB6 (SCL) and PB7 (SDA) as standard outputs */
    MGPIO_vSetMode(GPIO_PORTB, GPIO_PIN6, GPIO_MODE_OUTPUT);
    MGPIO_vSetMode(GPIO_PORTB, GPIO_PIN7, GPIO_MODE_OUTPUT);
    MGPIO_vSetOutputType(GPIO_PORTB, GPIO_PIN6, GPIO_OT_OPENDRAIN);
    MGPIO_vSetOutputType(GPIO_PORTB, GPIO_PIN7, GPIO_OT_OPENDRAIN);

    MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN7, GPIO_HIGH); // Release SDA

    /* 3. Send 9 Clock pulses on SCL to trick the stuck sensor into finishing */
    for(int i = 0; i < 9; i++)
    {
        MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN6, GPIO_LOW); // SCL Low
        for(volatile int j = 0; j < 100; j++);
        MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN6, GPIO_HIGH); // SCL High
        for(volatile int j = 0; j < 100; j++);
    }

    /* 4. Generate a manual I2C STOP condition */
    MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN6, GPIO_LOW);
    MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN7, GPIO_LOW);
    for(volatile int j = 0; j < 100; j++);
    MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN6, GPIO_HIGH);
    for(volatile int j = 0; j < 100; j++);
    MGPIO_vSetPinValue(GPIO_PORTB, GPIO_PIN7, GPIO_HIGH);

    /* 5. Return pins to Alternate Function (AF4 for I2C1) */
    MGPIO_vSetMode(GPIO_PORTB, GPIO_PIN6, GPIO_MODE_ALF);
    MGPIO_vSetMode(GPIO_PORTB, GPIO_PIN7, GPIO_MODE_ALF);

    /* 6. Hardware reset the I2C silicon to clear BUSY flags */
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_SWRST);
    for(volatile u32 i = 0; i < 100; i++);
    CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_SWRST);

    /* 7. Re-initialize the I2C registers */
    MI2C_vInit();
}
void MI2C_vInit(void)
{
    /* 1. Disable the I2C peripheral */
    CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_PE);

    /* 2. Force a Software Reset (Clears locked BUSY flag after pressing Reset button) */
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_SWRST);
    for(volatile u32 i = 0; i < 100; i++); // Short delay
    CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_SWRST);

    /* 3. Set the APB1 clock frequency in CR2 */
    I2C_SELECTED_PERIPHERAL->CR2 &= ~(0x3F);
    I2C_SELECTED_PERIPHERAL->CR2 |= (I2C_APB1_FREQ_MHZ & 0x3F);

    /* 4. Speed (CCR) and 5. longest rise of the lines (TRISE), RM0368 18.6.8 and 18.6.9 */
#if I2C_CLOCK_SPEED > 100000U
    I2C_SELECTED_PERIPHERAL->CCR = (1U << 15) | ((I2C_APB1_FREQ_MHZ * 1000000U + 3U * I2C_CLOCK_SPEED - 1U) / (3U * I2C_CLOCK_SPEED));
    I2C_SELECTED_PERIPHERAL->TRISE = I2C_APB1_FREQ_MHZ * 300U / 1000U + 1U;
#else
    I2C_SELECTED_PERIPHERAL->CCR = (I2C_APB1_FREQ_MHZ * 1000000U) / (I2C_CLOCK_SPEED * 2U);
    I2C_SELECTED_PERIPHERAL->TRISE = I2C_APB1_FREQ_MHZ + 1U;
#endif

    /* 6. Enable the I2C peripheral */
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_PE);
}

void MI2C_vSendStart(void)
{
    u32 L_u32Timeout = I2C_TIMEOUT;
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_START);

    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_SB))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return; }
    }
}

void MI2C_vSendStop(void)
{
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);
}

void MI2C_vSendSlaveAddress(u8 A_u8SlaveAddress, u8 A_u8ReadWrite)
{
    u32 L_u32Timeout = I2C_TIMEOUT;
    u8 L_u8AddressByte = (A_u8SlaveAddress << 1) | A_u8ReadWrite;

    I2C_SELECTED_PERIPHERAL->DR = L_u8AddressByte;

    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_ADDR))
    {
        /* Also abort immediately if the sensor sends a NACK (AF bit 10) */
        if(GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF) || (--L_u32Timeout == 0))
        {
            CLR_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF);
            MI2C_vBusRecover();
            return;
        }
    }

    /* Clear ADDR flag by reading SR1 then SR2 */
    volatile u32 L_u32DummyRead;
    L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR1;
    L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR2;
    (void)L_u32DummyRead;
}

void MI2C_vTransmitByte(u8 A_u8Data)
{
    u32 L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_TXE))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return; }
    }

    I2C_SELECTED_PERIPHERAL->DR = A_u8Data;

    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_BTF))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return; }
    }
}

u8 MI2C_u8ReceiveByteWithAck(void)
{
    u32 L_u32Timeout = I2C_TIMEOUT;
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_ACK);

    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_RXNE))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return 0; }
    }

    return (u8)(I2C_SELECTED_PERIPHERAL->DR);
}

u8 MI2C_u8ReceiveByteWithNack(void)
{
    u32 L_u32Timeout = I2C_TIMEOUT;
    CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_ACK);

    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_RXNE))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return 0; }
    }

    return (u8)(I2C_SELECTED_PERIPHERAL->DR);
}

u8 MI2C_u8ReadBurst(u8 A_u8SlaveAddress, u8 A_u8RegAddress, u8 *A_pu8Buf, u16 A_u16Len)
{
    u32 L_u32Timeout;
    volatile u32 L_u32DummyRead;

    if((A_pu8Buf == NULL) || (A_u16Len == 0))
    {
        return 0;
    }

    /* 1. Wait until bus is not busy */
    L_u32Timeout = I2C_TIMEOUT;
    while(GET_BIT(I2C_SELECTED_PERIPHERAL->SR2, I2C_SR2_BUSY))
    {
        if(--L_u32Timeout == 0) { goto err; }
    }

    /* 2. Enable ACK and generate START */
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_ACK);
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_START);

    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_SB))
    {
        if(--L_u32Timeout == 0) { goto err; }
    }

    /* 3. Send slave address (WRITE) */
    I2C_SELECTED_PERIPHERAL->DR = (u8)((A_u8SlaveAddress << 1) | I2C_WRITE);

    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_ADDR))
    {
        if(GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF) || (--L_u32Timeout == 0))
        {
            goto err;
        }
    }
    L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR1;
    L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR2;
    (void)L_u32DummyRead;

    /* 4. Send register address */
    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_TXE))
    {
        if(--L_u32Timeout == 0) { goto err; }
    }
    I2C_SELECTED_PERIPHERAL->DR = A_u8RegAddress;

    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_BTF))
    {
        if(GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF) || (--L_u32Timeout == 0))
        {
            goto err;
        }
    }

    /* 5. Repeated START */
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_START);

    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_SB))
    {
        if(--L_u32Timeout == 0) { goto err; }
    }

    /* 6. Send slave address (READ) */
    I2C_SELECTED_PERIPHERAL->DR = (u8)((A_u8SlaveAddress << 1) | I2C_READ);

    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_ADDR))
    {
        if(GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF) || (--L_u32Timeout == 0))
        {
            goto err;
        }
    }

    if(A_u16Len == 1)
    {
        /* 7. Single-byte read: clear ACK, clear ADDR, set STOP, then read DR */
        CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_ACK);
        L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR1;
        L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR2;
        (void)L_u32DummyRead;
        SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);

        L_u32Timeout = I2C_TIMEOUT;
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_RXNE))
        {
            if(--L_u32Timeout == 0) { goto err; }
        }
        A_pu8Buf[0] = (u8)(I2C_SELECTED_PERIPHERAL->DR);
    }
    else if(A_u16Len == 2)
    {
        /* Two bytes: POS moves the NACK to the second (RM0368, 18.3.3) */
        SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_POS);
        L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR1;
        L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR2;
        (void)L_u32DummyRead;
        CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_ACK);

        L_u32Timeout = I2C_TIMEOUT;
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_BTF))
        {
            if(--L_u32Timeout == 0) { goto err; }
        }
        SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);
        A_pu8Buf[0] = (u8)(I2C_SELECTED_PERIPHERAL->DR);
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_RXNE) && --L_u32Timeout);
        A_pu8Buf[1] = (u8)(I2C_SELECTED_PERIPHERAL->DR);
        L_u32Timeout = I2C_TIMEOUT;         /* CR1 must not be written while a STOP is on its way */
        while(GET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP) && --L_u32Timeout);
        CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_POS);
    }
    else
    {
        /*
         * 8. Three bytes or more. The NACK must be ready before the last byte comes in, so the end begins
         * with three bytes left: one in DR, one in the shift register, and the last not yet sent. Beginning
         * it with two left, as before, acknowledged the last byte too: the sensor then went on to send
         * another one and could hold SDA low.
         */
        L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR1;
        L_u32DummyRead = I2C_SELECTED_PERIPHERAL->SR2;
        (void)L_u32DummyRead;

        for(u16 i = 0; i < (A_u16Len - 3); i++)
        {
            L_u32Timeout = I2C_TIMEOUT;
            while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_RXNE))
            {
                if(--L_u32Timeout == 0) { goto err; }
            }
            A_pu8Buf[i] = (u8)(I2C_SELECTED_PERIPHERAL->DR);
        }

        L_u32Timeout = I2C_TIMEOUT;
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_BTF))
        {
            if(--L_u32Timeout == 0) { goto err; }
        }
        CLR_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_ACK);
        A_pu8Buf[A_u16Len - 3] = (u8)(I2C_SELECTED_PERIPHERAL->DR);

        L_u32Timeout = I2C_TIMEOUT;
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_BTF))
        {
            if(--L_u32Timeout == 0) { goto err; }
        }
        SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);
        A_pu8Buf[A_u16Len - 2] = (u8)(I2C_SELECTED_PERIPHERAL->DR);
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_RXNE) && --L_u32Timeout);
        A_pu8Buf[A_u16Len - 1] = (u8)(I2C_SELECTED_PERIPHERAL->DR);
    }

    return 1;

err:
    /* No answer from that address is no fault of the bus: a STOP is enough, and quick */
    if(GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF))
    {
        CLR_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF);
        SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);
        return 0;
    }
    MI2C_vBusRecover();
    return 0;
}

u8 MI2C_u8WriteRegister(u8 A_u8SlaveAddress, u8 A_u8RegAddress, u8 A_u8Data)
{
    const u8 L_u8Bytes[3] = {(u8)((A_u8SlaveAddress << 1) | I2C_WRITE), A_u8RegAddress, A_u8Data};
    u32 L_u32Timeout = I2C_TIMEOUT;

    while(GET_BIT(I2C_SELECTED_PERIPHERAL->SR2, I2C_SR2_BUSY))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return 0; }
    }
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_START);
    L_u32Timeout = I2C_TIMEOUT;
    while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_SB))
    {
        if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return 0; }
    }
    for(u8 i = 0; i < 3; i++)
    {
        u8 L_u8Flag = (i == 0) ? I2C_SR1_ADDR : I2C_SR1_BTF;
        I2C_SELECTED_PERIPHERAL->DR = L_u8Bytes[i];
        L_u32Timeout = I2C_TIMEOUT;
        while(!GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, L_u8Flag))
        {
            if(GET_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF))
            {
                CLR_BIT(I2C_SELECTED_PERIPHERAL->SR1, I2C_SR1_AF);
                SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);
                return 0;
            }
            if(--L_u32Timeout == 0) { MI2C_vBusRecover(); return 0; }
        }
        if(i == 0) { (void)I2C_SELECTED_PERIPHERAL->SR2; }
    }
    SET_BIT(I2C_SELECTED_PERIPHERAL->CR1, I2C_CR1_STOP);
    return 1;
}
