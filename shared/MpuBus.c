#include "CarPlatform.h"
#include "MpuBus.h"
#ifdef LINECAR_MSPM0
/* PA26 and PA27 emulate open drain by switching the grounded output off. */
#define SCL DL_GPIO_PIN_26
#define SDA DL_GPIO_PIN_27
static void Release(uint32_t Pins) { DL_GPIO_disableOutput(GPIOA, Pins); }
static void PullLow(uint32_t Pins) { DL_GPIO_enableOutput(GPIOA, Pins); }
static uint8_t IsHigh(uint32_t Pin) { return DL_GPIO_readPins(GPIOA, Pin) != 0u; }
static void HalfPeriod(void) { delay_cycles(160u); }

void MpuBus_Init(void)
{
    Release(SCL | SDA);
    DL_GPIO_clearPins(GPIOA, SCL | SDA);
    DL_GPIO_initDigitalInput(IOMUX_PINCM59);
    DL_GPIO_initDigitalInput(IOMUX_PINCM60);
}
#else
#include "Delay.h"
#define SCL GPIO_Pin_5
#define SDA GPIO_Pin_8
static void Release(uint16_t Pins) { GPIO_SetBits(GPIOA, Pins); }
static void PullLow(uint16_t Pins) { GPIO_ResetBits(GPIOA, Pins); }
static uint8_t IsHigh(uint16_t Pin) { return GPIO_ReadInputDataBit(GPIOA, Pin); }
static void HalfPeriod(void) { Delay_us(5u); }

void MpuBus_Init(void)
{
    GPIO_InitTypeDef Pins;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_SetBits(GPIOA, SCL | SDA);
    Pins.GPIO_Pin = SCL | SDA;
    Pins.GPIO_Mode = GPIO_Mode_Out_OD;
    Pins.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &Pins);
}
#endif

static uint8_t ReleaseClock(void)
{
    uint8_t Attempt;
    Release(SCL);
    for (Attempt = 0u; Attempt < 10u; ++Attempt)
    {
        if (IsHigh(SCL)) return 1u;
        HalfPeriod();
    }
    return 0u;
}

static uint8_t Start(void)
{
    Release(SDA);
    HalfPeriod();
    if (!ReleaseClock() || !IsHigh(SDA)) return 0u;
    HalfPeriod();
    PullLow(SDA);
    HalfPeriod();
    PullLow(SCL);
    return 1u;
}

static void Stop(void)
{
    PullLow(SCL | SDA);
    HalfPeriod();
    ReleaseClock();
    HalfPeriod();
    Release(SDA);
    HalfPeriod();
}

/* Return sampled SDA, or -1 if the clock stays low. A logical one releases SDA. */
static int ClockBit(uint8_t Bit)
{
    int Sample;
    if (Bit) Release(SDA);
    else PullLow(SDA);
    HalfPeriod();
    if (!ReleaseClock()) return -1;
    HalfPeriod();
    Sample = (int)IsHigh(SDA);
    PullLow(SCL);
    return Sample;
}

static uint8_t WriteByte(uint8_t Byte)
{
    uint8_t Mask;
    for (Mask = 0x80u; Mask != 0u; Mask >>= 1)
        if (ClockBit(Byte & Mask) < 0) return 0u;
    return ClockBit(1u) == 0; /* ACK from device */
}

uint8_t MpuBus_Write(uint8_t Address, uint8_t Register, uint8_t Value)
{
    uint8_t Ok = Start() && WriteByte((uint8_t)(Address << 1)) &&
                 WriteByte(Register) && WriteByte(Value);
    Stop();
    return Ok;
}

uint8_t MpuBus_Read(uint8_t Address, uint8_t Register, uint8_t *Data, uint8_t Length)
{
    uint8_t Index, Mask;
    uint8_t Ok = Start() && WriteByte((uint8_t)(Address << 1)) && WriteByte(Register) &&
                 Start() && WriteByte((uint8_t)((Address << 1) | 1u));
    for (Index = 0u; Ok && Index < Length; ++Index)
    {
        Data[Index] = 0u;
        for (Mask = 0x80u; Mask != 0u; Mask >>= 1)
        {
            int Bit = ClockBit(1u);
            if (Bit < 0) { Ok = 0u; break; }
            if (Bit) Data[Index] |= Mask;
        }
        if (Ok) Ok = ClockBit(Index + 1u == Length) >= 0; /* NACK final byte */
    }
    Stop();
    return Ok;
}
