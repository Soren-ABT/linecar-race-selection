#include "CarPlatform.h"
#include "Grayscale.h"
#include "MspBoard.h"
#include "WheelDrive.h"
#include "WheelEncoder.h"

/* MSPM0G3507SPTR (LQFP-48), header pins of the competition minimum system. */
void MspBoard_Init(void)
{
    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    DL_TimerA_reset(TIMA0);
    DL_UART_Main_reset(UART1);
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);
    DL_TimerA_enablePower(TIMA0);
    DL_UART_Main_enablePower(UART1);
    delay_cycles(32u);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);
}

static void PulledUpInput(uint32_t Index)
{
    DL_GPIO_initDigitalInputFeatures(Index, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
                                    DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
}

void Grayscale_Init(void)
{
    static const uint8_t Pads[GRAY_CHANNELS] = {IOMUX_PINCM19, IOMUX_PINCM20, IOMUX_PINCM21,
        IOMUX_PINCM22, IOMUX_PINCM34, IOMUX_PINCM35, IOMUX_PINCM36, IOMUX_PINCM37,
        IOMUX_PINCM38, IOMUX_PINCM39};
    unsigned i;
    for (i = 0; i < GRAY_CHANNELS; ++i) PulledUpInput(Pads[i]);
}

void Grayscale_Request(void) { /* Parallel GPIO, sampled once per control tick. */ }

uint8_t Grayscale_TakeFrame(uint16_t *Bits)
{
    *Bits = (uint16_t)(DL_GPIO_readPins(GPIOA, 0x3FFu << 8) >> 8);
    return 1u;
}

static uint32_t PwmPeriod;
static const DL_TIMER_CC_INDEX Channels[4] = {DL_TIMER_CC_0_INDEX, DL_TIMER_CC_1_INDEX,
                                              DL_TIMER_CC_2_INDEX, DL_TIMER_CC_3_INDEX};

void WheelDrive_Init(uint32_t TimerClockHz)
{
    static const DL_TimerA_ClockConfig Clock = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK, .divideRatio = DL_TIMER_CLOCK_DIVIDE_1, .prescale = 0u };
    DL_TimerA_PWMConfig Pwm = { .pwmMode = DL_TIMER_PWM_MODE_EDGE_ALIGN_UP,
        .period = TimerClockHz / CAR_PWM_HZ, .isTimerWithFourCC = true, .startTimer = DL_TIMER_STOP };
    unsigned i;
    PwmPeriod = Pwm.period;
    DL_TimerA_setClockConfig(TIMA0, &Clock);
    DL_TimerA_initPWMMode(TIMA0, &Pwm);
    for (i = 0; i < 4; ++i)
    {
        DL_Timer_overrideCCPOut(TIMA0, DL_TIMER_FORCE_OUT_LOW, DL_TIMER_FORCE_CMPL_OUT_DISABLED, Channels[i]);
        DL_TimerA_setCaptureCompareValue(TIMA0, 0, Channels[i]);
        DL_TimerA_setCaptCompUpdateMethod(TIMA0, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, Channels[i]);
    }
    DL_TimerA_setCCPDirection(TIMA0, DL_TIMER_CC0_OUTPUT | DL_TIMER_CC1_OUTPUT |
                                   DL_TIMER_CC2_OUTPUT | DL_TIMER_CC3_OUTPUT);
    DL_TimerA_enableShadowFeatures(TIMA0);
    DL_TimerA_enableClock(TIMA0);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM25, IOMUX_PINCM25_PF_TIMA0_CCP0);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM26, IOMUX_PINCM26_PF_TIMA0_CCP1);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM8, IOMUX_PINCM8_PF_TIMA0_CCP2);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM9, IOMUX_PINCM9_PF_TIMA0_CCP3);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_8 | DL_GPIO_PIN_9);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_3 | DL_GPIO_PIN_4);
    DL_TimerA_startCounter(TIMA0);
}

void WheelDrive_SetDuty(Wheel_t Wheel, uint16_t Permille)
{
    DL_TIMER_CC_INDEX Channel = Wheel == WHEEL_LEFT ? Channels[CAR_LEFT_PWM_ON_IN1 ? 0 : 1]
                                                     : Channels[CAR_RIGHT_PWM_ON_IN3 ? 2 : 3];
    if (Permille > 1000u) Permille = 1000u;
    if (Permille == 0u)
        DL_Timer_overrideCCPOut(TIMA0, DL_TIMER_FORCE_OUT_LOW, DL_TIMER_FORCE_CMPL_OUT_DISABLED, Channel);
    DL_TimerA_setCaptureCompareValue(TIMA0, PwmPeriod * Permille / 1000u, Channel);
    if (Permille != 0u)
        DL_Timer_overrideCCPOut(TIMA0, DL_TIMER_FORCE_OUT_DISABLED, DL_TIMER_FORCE_CMPL_OUT_DISABLED, Channel);
}

#define ENCODER_PINS (DL_GPIO_PIN_14 | DL_GPIO_PIN_15 | DL_GPIO_PIN_16 | DL_GPIO_PIN_17)
static volatile uint32_t Counts[WHEEL_COUNT];
static uint8_t LastAB[WHEEL_COUNT];

static uint8_t ReadAB(uint32_t Pins, unsigned PinA)
{
    return (uint8_t)((((Pins >> PinA) & 1u) << 1) | ((Pins >> (PinA + 1u)) & 1u));
}

void WheelEncoder_Init(void)
{
    uint32_t Pins;
    PulledUpInput(IOMUX_PINCM31);
    PulledUpInput(IOMUX_PINCM32);
    PulledUpInput(IOMUX_PINCM33);
    PulledUpInput(IOMUX_PINCM43);
    DL_GPIO_setLowerPinsPolarity(GPIOB, DL_GPIO_PIN_14_EDGE_RISE_FALL | DL_GPIO_PIN_15_EDGE_RISE_FALL);
    DL_GPIO_setUpperPinsPolarity(GPIOB, DL_GPIO_PIN_16_EDGE_RISE_FALL | DL_GPIO_PIN_17_EDGE_RISE_FALL);
    DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_PINS);
    Pins = DL_GPIO_readPins(GPIOB, ENCODER_PINS);
    LastAB[0] = ReadAB(Pins, 14u);
    LastAB[1] = ReadAB(Pins, 16u);
    DL_GPIO_enableInterrupt(GPIOB, ENCODER_PINS);
    NVIC_SetPriority(GPIOB_INT_IRQn, 0u);
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}

void GROUP1_IRQHandler(void)
{
    static const int8_t Steps[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
    static const int8_t Signs[WHEEL_COUNT] = {CAR_LEFT_ENCODER_SIGN, CAR_RIGHT_ENCODER_SIGN};
    uint32_t Pending, Pins;
    unsigned Wheel;
    if (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1) != DL_INTERRUPT_GROUP1_IIDX_GPIOB) return;
    Pending = DL_GPIO_getEnabledInterruptStatus(GPIOB, ENCODER_PINS);
    DL_GPIO_clearInterruptStatus(GPIOB, Pending);
    Pins = DL_GPIO_readPins(GPIOB, ENCODER_PINS);
    for (Wheel = 0; Wheel < WHEEL_COUNT; ++Wheel)
    {
        uint8_t AB = ReadAB(Pins, 14u + 2u * Wheel);
        Counts[Wheel] += (uint32_t)(Steps[(LastAB[Wheel] << 2) | AB] * Signs[Wheel]);
        LastAB[Wheel] = AB;
    }
}

int32_t WheelEncoder_Count(Wheel_t Wheel) { return (int32_t)Counts[Wheel]; }
float WheelEncoder_Rpm(Wheel_t Wheel, int32_t Delta)
{
    static const float Scale[WHEEL_COUNT] = {
        60.0f * CAR_CONTROL_HZ / (4.0f * CAR_LEFT_PPR * CAR_LEFT_GEAR),
        60.0f * CAR_CONTROL_HZ / (4.0f * CAR_RIGHT_PPR * CAR_RIGHT_GEAR) };
    return Delta * Scale[Wheel];
}

void MspSerial_Init(void)
{
    static const DL_UART_Main_ClockConfig Clock = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK, .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1 };
    static const DL_UART_Main_Config Format = { .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_TX_RX, .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE, .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE };
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM23, IOMUX_PINCM23_PF_UART1_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM24, IOMUX_PINCM24_PF_UART1_RX);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_6);
    DL_UART_Main_setClockConfig(UART1, &Clock);
    DL_UART_Main_init(UART1, &Format);
    DL_UART_Main_setOversampling(UART1, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART1, 17u, 23u);
    DL_UART_Main_disableFIFOs(UART1);
    DL_UART_Main_enableInterrupt(UART1, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_SetPriority(UART1_INT_IRQn, 1u);
    NVIC_EnableIRQ(UART1_INT_IRQn);
    DL_UART_Main_enable(UART1);
}
