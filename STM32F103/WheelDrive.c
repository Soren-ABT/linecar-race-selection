#include "stm32f10x.h"
#include "WheelDrive.h"

static uint16_t PwmPeriod;

void WheelDrive_Init(uint32_t TimerClockHz)
{
    GPIO_InitTypeDef Gpio;
    TIM_TimeBaseInitTypeDef TimeBase;
    TIM_OCInitTypeDef Pwm;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* Set the output latches before enabling the pins or the timer. */
    GPIO_ResetBits(GPIOA, GPIO_Pin_6 | GPIO_Pin_7);
    Gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    Gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    Gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &Gpio);

#ifdef LINECAR_10CH_4IN
    Gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_ResetBits(GPIOB, Gpio.GPIO_Pin);
#else
    GPIO_WriteBit(GPIOB, GPIO_Pin_12, CAR_LEFT_DIR_HIGH ? Bit_SET : Bit_RESET);
    GPIO_WriteBit(GPIOB, GPIO_Pin_13, CAR_RIGHT_DIR_HIGH ? Bit_SET : Bit_RESET);
    Gpio.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;
#endif
    GPIO_Init(GPIOB, &Gpio);

    PwmPeriod = (uint16_t)(TimerClockHz / CAR_PWM_HZ);
    TIM_TimeBaseStructInit(&TimeBase);
    TimeBase.TIM_Period = PwmPeriod - 1u;
    TIM_TimeBaseInit(TIM3, &TimeBase);

    TIM_OCStructInit(&Pwm);
    Pwm.TIM_OCMode = TIM_OCMode_PWM1;
    Pwm.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OC1Init(TIM3, &Pwm);
    TIM_OC2Init(TIM3, &Pwm);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
#ifdef LINECAR_10CH_4IN
    TIM_OC3Init(TIM3, &Pwm);
    TIM_OC4Init(TIM3, &Pwm);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
#endif
    TIM_Cmd(TIM3, ENABLE);

    Gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    Gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &Gpio);
#ifdef LINECAR_10CH_4IN
    Gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &Gpio);
#endif
}

void WheelDrive_SetDuty(Wheel_t Wheel, uint16_t Permille)
{
    if (Permille > 1000u) Permille = 1000u;
    uint16_t Compare = (uint16_t)((uint32_t)Permille * PwmPeriod / 1000u);

#ifdef LINECAR_10CH_4IN
    /* The other input remains low, so zero duty puts both ends at the same level. */
    if (Wheel == WHEEL_LEFT)
    {
        TIM_SetCompare1(TIM3, CAR_LEFT_PWM_ON_IN1 ? Compare : 0u);
        TIM_SetCompare2(TIM3, CAR_LEFT_PWM_ON_IN1 ? 0u : Compare);
    }
    else
    {
        TIM_SetCompare3(TIM3, CAR_RIGHT_PWM_ON_IN3 ? Compare : 0u);
        TIM_SetCompare4(TIM3, CAR_RIGHT_PWM_ON_IN3 ? 0u : Compare);
    }
#else
    if (Wheel == WHEEL_LEFT) TIM_SetCompare1(TIM3, Compare);
    else                    TIM_SetCompare2(TIM3, Compare);
#endif
}
