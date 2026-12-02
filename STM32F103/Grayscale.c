#include "stm32f10x.h"
#include "Grayscale.h"

#ifdef LINECAR_10CH_4IN

/* Ten consecutive inputs: D1 = PB6, D10 = PB15. */
#define GRAY_FIRST_PIN   6u
#define GRAY_MASK        ((1u << GRAY_CHANNELS) - 1u)

void Grayscale_Init(void)
{
    GPIO_InitTypeDef Gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    Gpio.GPIO_Pin = (uint16_t)(GRAY_MASK << GRAY_FIRST_PIN);
    Gpio.GPIO_Mode = GPIO_Mode_IPU;
    Gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &Gpio);
}

void Grayscale_Request(void)
{
    /* The sensor drives its outputs continuously. */
}

uint8_t Grayscale_TakeFrame(uint16_t *Bits)
{
    *Bits = (uint16_t)((GPIO_ReadInputData(GPIOB) >> GRAY_FIRST_PIN) & GRAY_MASK);
    return 1u;
}

#else

#define GRAY_REQUEST_BYTE    0x61u
#define GRAY_HEADER_FIRST    0x77u
#define GRAY_HEADER_SECOND   0x88u
#define GRAY_HEADER_SIZE     2u
#define GRAY_CRC_OFFSET      (GRAY_HEADER_SIZE + GRAY_CHANNELS)
#define GRAY_FRAME_SIZE      (GRAY_CRC_OFFSET + 2u)

static uint8_t Frame[GRAY_FRAME_SIZE];
static uint8_t Length;
static volatile uint16_t LatestBits; /* Bit 0 is D1. A set bit means the byte was 0x01. */
static volatile uint8_t FrameReady;

void Grayscale_Init(void)
{
    GPIO_InitTypeDef Gpio;
    USART_InitTypeDef Uart;
    NVIC_InitTypeDef Irq;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    Gpio.GPIO_Pin = GPIO_Pin_10;
    Gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    Gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &Gpio);

    Gpio.GPIO_Pin = GPIO_Pin_11;
    Gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &Gpio);

    USART_StructInit(&Uart);
    Uart.USART_BaudRate = 115200u;
    USART_Init(USART3, &Uart);
    Length = 0u;
    FrameReady = 0u;
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    Irq.NVIC_IRQChannel = USART3_IRQn;
    Irq.NVIC_IRQChannelPreemptionPriority = 1u;
    Irq.NVIC_IRQChannelSubPriority = 1u;
    Irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&Irq);
    USART_Cmd(USART3, ENABLE);
}

void Grayscale_Request(void)
{
    if (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == SET)
    {
        USART_SendData(USART3, GRAY_REQUEST_BYTE);
    }
}

uint8_t Grayscale_TakeFrame(uint16_t *Bits)
{
    uint32_t IrqMask = __get_PRIMASK();
    uint8_t Ready;

    __disable_irq();
    Ready = FrameReady;
    if (Ready)
    {
        *Bits = LatestBits;
        FrameReady = 0u;
    }
    __set_PRIMASK(IrqMask);
    return Ready;
}

static uint16_t FrameCrc(void)
{
    uint16_t Crc = 0xFFFFu;
    uint8_t Index, Bit;

    for (Index = 0u; Index < GRAY_CRC_OFFSET; ++Index)
    {
        Crc ^= Frame[Index];
        for (Bit = 0u; Bit < 8u; ++Bit)
        {
            Crc = (Crc & 1u) ? (uint16_t)((Crc >> 1) ^ 0xA001u) : (uint16_t)(Crc >> 1);
        }
    }
    return Crc;
}

static void ReceiveByte(uint8_t Byte)
{
    uint16_t Bits = 0u;
    uint16_t ReceivedCrc;
    uint8_t Channel;

    if (Length == 0u || (Length == 1u && Byte != GRAY_HEADER_SECOND) ||
        (Length >= GRAY_HEADER_SIZE && Length < GRAY_CRC_OFFSET && Byte > 1u))
    {
        Length = 0u;
        if (Byte == GRAY_HEADER_FIRST) Frame[Length++] = Byte;
        return;
    }

    Frame[Length++] = Byte;
    if (Length < GRAY_FRAME_SIZE) return;

    Length = 0u;
    ReceivedCrc = (uint16_t)(Frame[GRAY_CRC_OFFSET] |
                            ((uint16_t)Frame[GRAY_CRC_OFFSET + 1u] << 8));
    if (FrameCrc() != ReceivedCrc)
    {
        if (Byte == GRAY_HEADER_FIRST) Frame[Length++] = Byte;
        return;
    }

    for (Channel = 0u; Channel < GRAY_CHANNELS; ++Channel)
    {
        Bits |= (uint16_t)((uint16_t)Frame[GRAY_HEADER_SIZE + Channel] << Channel);
    }
    LatestBits = Bits;
    FrameReady = 1u;
}

void USART3_IRQHandler(void)
{
    const uint16_t Errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;
    uint16_t Status = (uint16_t)USART3->SR;

    if ((Status & (USART_SR_RXNE | Errors)) != 0u)
    {
        /* Reading SR then DR clears the receive/error flags. */
        uint8_t Byte = (uint8_t)USART3->DR;
        if ((Status & Errors) != 0u) Length = 0u;
        else                        ReceiveByte(Byte);
    }
}

#endif
