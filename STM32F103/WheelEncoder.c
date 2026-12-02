#include "stm32f10x.h"
#include "WheelEncoder.h"

typedef struct
{
    uint16_t PinA;
    uint16_t PinB;
    int8_t Sign;
    float RpmPerCount;
} EncoderConfig_t;

static const EncoderConfig_t Config[WHEEL_COUNT] =
{
    {GPIO_Pin_2, GPIO_Pin_1, CAR_LEFT_ENCODER_SIGN,
     60.0f * CAR_CONTROL_HZ / (4.0f * CAR_LEFT_PPR * CAR_LEFT_GEAR)},
    {GPIO_Pin_4, GPIO_Pin_3, CAR_RIGHT_ENCODER_SIGN,
     60.0f * CAR_CONTROL_HZ / (4.0f * CAR_RIGHT_PPR * CAR_RIGHT_GEAR)}
};

/* Index is (previous AB << 2) | current AB. Two-bit jumps count as zero. */
static const int8_t QuadTable[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static volatile uint32_t Count[WHEEL_COUNT];
static uint8_t LastState[WHEEL_COUNT];

static uint8_t ReadState(Wheel_t Wheel)
{
    uint16_t Pins = GPIO_ReadInputData(GPIOA);
    uint8_t A = (Pins & Config[Wheel].PinA) != 0u;
    uint8_t B = (Pins & Config[Wheel].PinB) != 0u;
    return (uint8_t)((A << 1) | B);
}

void WheelEncoder_Init(void)
{
    const uint32_t Lines = EXTI_Line1 | EXTI_Line2 | EXTI_Line3 | EXTI_Line4;
    GPIO_InitTypeDef Gpio;
    EXTI_InitTypeDef Exti;
    NVIC_InitTypeDef Irq;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    Gpio.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;
    Gpio.GPIO_Mode = GPIO_Mode_IPU;
    Gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &Gpio);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource1);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource2);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource3);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource4);

    Exti.EXTI_Line = Lines;
    Exti.EXTI_Mode = EXTI_Mode_Interrupt;
    Exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    Exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&Exti);
    EXTI_ClearITPendingBit(Lines);

    Count[WHEEL_LEFT] = 0u;
    Count[WHEEL_RIGHT] = 0u;
    LastState[WHEEL_LEFT] = ReadState(WHEEL_LEFT);
    LastState[WHEEL_RIGHT] = ReadState(WHEEL_RIGHT);

    Irq.NVIC_IRQChannelPreemptionPriority = 1u;
    Irq.NVIC_IRQChannelSubPriority = 0u;
    Irq.NVIC_IRQChannelCmd = ENABLE;
    Irq.NVIC_IRQChannel = EXTI1_IRQn;
    NVIC_Init(&Irq);
    Irq.NVIC_IRQChannel = EXTI2_IRQn;
    NVIC_Init(&Irq);
    Irq.NVIC_IRQChannel = EXTI3_IRQn;
    NVIC_Init(&Irq);
    Irq.NVIC_IRQChannel = EXTI4_IRQn;
    NVIC_Init(&Irq);
}

int32_t WheelEncoder_Count(Wheel_t Wheel)
{
    return (int32_t)Count[Wheel];
}

float WheelEncoder_Rpm(Wheel_t Wheel, int32_t Delta)
{
    return (float)Delta * Config[Wheel].RpmPerCount;
}

static void DecodeEdge(Wheel_t Wheel, uint32_t Line)
{
    uint8_t Current;
    int32_t Step;

    if (EXTI_GetITStatus(Line) != SET) return;
    EXTI_ClearITPendingBit(Line);
    Current = ReadState(Wheel);
    Step = QuadTable[(LastState[Wheel] << 2) | Current] * Config[Wheel].Sign;
    Count[Wheel] += (uint32_t)Step;
    LastState[Wheel] = Current;
}

void EXTI1_IRQHandler(void) { DecodeEdge(WHEEL_LEFT, EXTI_Line1); }
void EXTI2_IRQHandler(void) { DecodeEdge(WHEEL_LEFT, EXTI_Line2); }
void EXTI3_IRQHandler(void) { DecodeEdge(WHEEL_RIGHT, EXTI_Line3); }
void EXTI4_IRQHandler(void) { DecodeEdge(WHEEL_RIGHT, EXTI_Line4); }
