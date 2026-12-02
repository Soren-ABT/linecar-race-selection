#include "CarPlatform.h"
#include "Car.h"
#include "Grayscale.h"
#include "PID.h"
#include "WheelDrive.h"
#include "WheelEncoder.h"
#ifdef LINECAR_10CH_4IN
#include "LineTracker.h"
#include "Mpu6050.h"
static LineTracker_t Tracker;
static HRace_t Race;
#if defined(LINECAR_SIM)
const HRace_t *Car_SimRace(void) { return &Race; }
#endif
#endif

#define CONTROL_PERIOD_S       (1.0f / CAR_CONTROL_HZ)
#define BOOT_TICKS             (CAR_CONTROL_HZ * 300u / 1000u)
#define STALL_TICKS            (CAR_CONTROL_HZ * 450u / 1000u)
#define STALL_PWM              200u
#define REVERSE_TICKS          (CAR_CONTROL_HZ * 200u / 1000u)
#define REVERSE_PWM            150u
#define REVERSE_RPM            (-20.0f)

typedef struct
{
    PID_t Pid;
    float RequestedRpm;
    uint16_t StallTicks;
    uint16_t ReverseTicks;
} WheelControl_t;

static WheelControl_t Control[WHEEL_COUNT];
static volatile CarStatus_t Status;
static volatile uint32_t Tick;
static uint16_t BootTicksRemaining = BOOT_TICKS;
static uint16_t GrayAge = CAR_GRAY_TIMEOUT_TICKS;
static uint16_t LostTicks;
static uint16_t TestTicksRemaining;
static Wheel_t TestWheel;

static void StopOutputs(CarMode_t Mode)
{
    Wheel_t Wheel;
#ifdef LINECAR_10CH_4IN
    if (Status.Mode == CAR_TRACKING && Status.Course)
        Status.RouteElapsedTicks = Tick - Status.RouteStartTick;
#endif
    for (Wheel = WHEEL_LEFT; Wheel < WHEEL_COUNT; ++Wheel)
    {
        WheelDrive_SetDuty(Wheel, 0u);
        Control[Wheel].RequestedRpm = 0.0f;
        Control[Wheel].StallTicks = 0u;
        Control[Wheel].ReverseTicks = 0u;
        Control[Wheel].Pid.OutMin = 0;
        Control[Wheel].Pid.OutMax = CAR_PWM_LIMIT;
        PID_Reset(&Control[Wheel].Pid, Status.Wheel[Wheel].Rpm);
        Status.Wheel[Wheel].TargetRpm = 0.0f;
        Status.Wheel[Wheel].Duty = 0u;
    }
    LostTicks = 0u;
    TestTicksRemaining = 0u;
    Status.Mode = Mode;
#ifdef LINECAR_10CH_4IN
    LineTracker_Reset(&Tracker, Status.PacePercent);
    Status.GyroUsed = 0u;
#endif
}

void Car_Init(void)
{
    uint32_t TimerClock;
    Wheel_t Wheel;
    CarStatus_t Initial = { .Mode = CAR_BOOT };
#if defined(LINECAR_SIM)
    TimerClock = 0u;
#elif defined(LINECAR_MSPM0)
    TimerClock = 32000000u;
#else
    RCC_ClocksTypeDef Clocks;
    TIM_TimeBaseInitTypeDef Timer;
    NVIC_InitTypeDef Irq;

    RCC_GetClocksFreq(&Clocks);
    TimerClock = Clocks.PCLK1_Frequency;
    if (Clocks.PCLK1_Frequency != Clocks.HCLK_Frequency) TimerClock *= 2u;
#endif
    Status = Initial;
    Tick = 0u;
    BootTicksRemaining = BOOT_TICKS;
    GrayAge = CAR_GRAY_TIMEOUT_TICKS;
#ifdef LINECAR_10CH_4IN
    Status.Stable = 1u;
    Status.PacePercent = 100u;
#endif

    WheelDrive_Init(TimerClock);
    WheelEncoder_Init();
    Grayscale_Init();
    for (Wheel = WHEEL_LEFT; Wheel < WHEEL_COUNT; ++Wheel)
    {
        PID_Init(&Control[Wheel].Pid, CAR_SPEED_KP, CAR_SPEED_KI, CAR_SPEED_KD,
                 CONTROL_PERIOD_S, 0.0f, CAR_PWM_LIMIT);
        Control[Wheel].Pid.IsepErr = 150.0f;
        Control[Wheel].Pid.DAlpha = 0.30f;
    }
    StopOutputs(CAR_BOOT);

#ifdef LINECAR_MSPM0
    SysTick_Config(TimerClock / CAR_CONTROL_HZ);
    NVIC_SetPriority(SysTick_IRQn, 2u);
#elif !defined(LINECAR_SIM)
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    TIM_TimeBaseStructInit(&Timer);
    Timer.TIM_Prescaler = TimerClock / 1000000u - 1u;
    Timer.TIM_Period = 1000000u / CAR_CONTROL_HZ - 1u;
    TIM_TimeBaseInit(TIM4, &Timer);
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);

    Irq.NVIC_IRQChannel = TIM4_IRQn;
    Irq.NVIC_IRQChannelPreemptionPriority = 2u;
    Irq.NVIC_IRQChannelSubPriority = 0u;
    Irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&Irq);
    TIM_Cmd(TIM4, ENABLE);
#endif
}

static uint8_t CanStart(void)
{
    return Status.Mode == CAR_IDLE || Status.Mode == CAR_LINE_LOST ||
#ifdef LINECAR_10CH_4IN
           Status.Mode == CAR_ROUTE_FINISHED || Status.Mode == CAR_ROUTE_LOST ||
#endif
           Status.Mode == CAR_GRAY_TIMEOUT;
}

#ifdef LINECAR_10CH_4IN
uint8_t Car_SetTrackingMode(uint8_t Stable)
{
    uint32_t Mask = __get_PRIMASK();
    uint8_t Allowed;
    __disable_irq();
    Allowed = CanStart() && (Stable || Status.Course == 0u);
    if (Allowed && Status.Stable != Stable)
    {
        Status.Stable = Stable;
        Status.LineVisible = Status.Ambiguous = 0u;
        LineTracker_Reset(&Tracker, Status.PacePercent);
    }
    __set_PRIMASK(Mask);
    return Allowed;
}

uint8_t Car_SetRoute(uint8_t laps)
{
    if (laps==0u) return Car_SelectCourse(H_LINE);
    if (laps==1u) return Car_SelectCourse(H_TASK3);
    if (laps==4u) return Car_SelectCourse(H_TASK4);
    return 0;
}

uint8_t Car_SetOdometry(int distance,int turn,int bias)
{
    int clear=distance==0 && turn==0 && bias==0;
    if (!clear && !HNav_ValidPrior(distance,turn,bias)) return 0;
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    uint8_t allowed=CanStart();
    if (allowed) {
        Status.OdomDistance=(int16_t)distance;
        Status.OdomTurn=(int16_t)turn;
        Status.OdomBias=(int16_t)bias;
    }
    __set_PRIMASK(mask);
    return allowed;
}

uint8_t Car_SelectCourse(HTask_t course)
{
    uint32_t Mask = __get_PRIMASK();
    __disable_irq();
    uint8_t Allowed=CanStart() && (unsigned)course<=(unsigned)H_TASK4;
    if (Allowed)
    {
        StopOutputs(CAR_IDLE);
        Status.Course=course;
        Status.RouteLaps=course==H_TASK4 ? 4u : (uint8_t)(course==H_TASK2 || course==H_TASK3);
        Status.RouteSignals = 0;
        Status.RouteElapsedTicks = 0;
        Status.RouteStage = H_CROSS;
        if (course!=H_LINE) Status.Stable=1u;
        Status.LineVisible = 0u;
    }
    __set_PRIMASK(Mask);
    return Allowed;
}

uint8_t Car_SetPace(uint8_t Percent)
{
    uint32_t Mask = __get_PRIMASK();
    uint8_t Allowed;
    __disable_irq();
    Allowed = CanStart() && Status.Stable && Percent >= 40u && Percent <= 100u;
    if (Allowed)
    {
        Status.PacePercent = Percent;
        LineTracker_Reset(&Tracker, Percent);
        Status.LineVisible = 0u;
    }
    __set_PRIMASK(Mask);
    return Allowed;
}
#endif

void Car_Start(void)
{
    uint32_t IrqMask = __get_PRIMASK();

    __disable_irq();
    if (CanStart())
    {
        if (!Status.GrayFresh)       Status.Mode = CAR_GRAY_TIMEOUT;
#ifdef LINECAR_10CH_4IN
        else if (Status.Course)
        {
            HRace_StartTask(&Race,Status.Course);
            if (Status.OdomDistance)
                HNav_UsePrior(&Race.Nav,Status.OdomDistance,Status.OdomTurn,Status.OdomBias);
            Status.RouteStartTick = Status.RouteSignalTick = Tick;
            Status.RouteElapsedTicks = 0;
            Status.RouteSignals = Race.Signals;
            Status.RouteStage = Race.Stage;
            Control[0].Pid.OutMax = Control[1].Pid.OutMax = CAR_H_PWM_LIMIT;
            Status.Mode = CAR_TRACKING;
        }
#endif
        else if (!Status.LineVisible) Status.Mode = CAR_LINE_LOST;
        else                         Status.Mode = CAR_TRACKING;
    }
    __set_PRIMASK(IrqMask);
}

void Car_Stop(void)
{
    uint32_t IrqMask = __get_PRIMASK();
    CarMode_t Mode;

    __disable_irq();
    Mode = Status.Mode;
    if (Mode != CAR_BOOT && Mode != CAR_FAULT) Mode = CAR_IDLE;
    StopOutputs(Mode);
    __set_PRIMASK(IrqMask);
}

void Car_TestWheel(Wheel_t Wheel)
{
    uint32_t IrqMask = __get_PRIMASK();

    __disable_irq();
    if (CanStart())
    {
        TestWheel = Wheel;
        TestTicksRemaining = CAR_TEST_TICKS;
        Status.Mode = CAR_WHEEL_TEST;
    }
    __set_PRIMASK(IrqMask);
}

void Car_ClearFault(void)
{
    uint32_t IrqMask = __get_PRIMASK();

    __disable_irq();
    if (Status.Mode == CAR_FAULT)
    {
        Status.Fault = CAR_FAULT_NONE;
        StopOutputs(CAR_IDLE);
    }
    __set_PRIMASK(IrqMask);
}

uint32_t Car_GetTick(void)
{
    return Tick;
}

void Car_GetStatus(CarStatus_t *Snapshot)
{
    uint32_t IrqMask = __get_PRIMASK();

    __disable_irq();
    *Snapshot = Status;
#ifdef LINECAR_10CH_4IN
    if (Status.Mode == CAR_TRACKING && Status.Course)
        Snapshot->RouteElapsedTicks = Tick - Status.RouteStartTick;
#endif
    __set_PRIMASK(IrqMask);
}

static void UpdateGrayStatus(void)
{
    const uint16_t ChannelMask = (1u << GRAY_CHANNELS) - 1u;
    const int32_t Edge = GRAY_CHANNELS - 1u;
    uint16_t Raw, OnLine;
    uint8_t Channel, Hits = 0u;
    int32_t Sum = 0;

    if (Grayscale_TakeFrame(&Raw))
    {
        GrayAge = 0u;
        Status.GrayBits = Raw;
        Status.LineVisible = 0u;
        Status.LinePosition = 0.0f;
        OnLine = CAR_GRAY_LINE_VALUE == 0u ? (Raw ^ ChannelMask) : Raw;

        /* An empty row or a fully covered row gives no usable steering position. */
#ifdef LINECAR_10CH_4IN
        if (Status.Stable)
        {
            float Position;
            Status.LineVisible = LineTracker_Observe(&Tracker, OnLine, &Position);
            Status.LinePosition = Position;
            Status.Ambiguous = Tracker.Ambiguous;
        }
        else
#endif
        if (OnLine != 0u && OnLine != ChannelMask)
        {
            for (Channel = 0u; Channel < GRAY_CHANNELS; ++Channel)
            {
                if ((OnLine & (1u << Channel)) != 0u)
                {
                    Sum += 2 * (int32_t)Channel - Edge;
                    ++Hits;
                }
            }
            if (!CAR_GRAY_D1_ON_LEFT) Sum = -Sum;
            Status.LinePosition = (float)Sum / (Hits * Edge);
            Status.LineVisible = 1u;
        }
    }
    else if (GrayAge < CAR_GRAY_TIMEOUT_TICKS)
    {
        ++GrayAge;
    }
    Status.GrayFresh = GrayAge < CAR_GRAY_TIMEOUT_TICKS;
}

static uint16_t UpdateSpeedPid(Wheel_t Wheel)
{
    WheelControl_t *Loop = &Control[Wheel];
    float Target = Status.Wheel[Wheel].TargetRpm;
    float Change = Loop->RequestedRpm - Target;
    float Rpm = Status.Wheel[Wheel].Rpm;

    if (Loop->RequestedRpm <= 0.0f)
    {
        Status.Wheel[Wheel].TargetRpm = 0.0f;
        PID_Reset(&Loop->Pid, Rpm);
        return 0u;
    }
    if (Change > CAR_ACCEL_RPM_PER_TICK)        Change = CAR_ACCEL_RPM_PER_TICK;
    else if (Change < -CAR_ACCEL_RPM_PER_TICK) Change = -CAR_ACCEL_RPM_PER_TICK;
    Target += Change;
    Status.Wheel[Wheel].TargetRpm = Target;
#ifdef LINECAR_10CH_4IN
#if defined(LINECAR_BENCH_PREVIOUS)
    if (Status.Course)
#else
    if (Status.Course || Status.Stable)
#endif
    {
        float ceiling = Status.Course ? CAR_H_PWM_LIMIT : CAR_PWM_LIMIT;
        float Feed = 32.0f + (Status.Course ? 3.65f : 3.60f)*Target;
#if CAR_H_FAST_PLAN
        if (Status.Course && Tick-Status.RouteStartTick>12u) {
            float available=Race.WheelLimit[Wheel];
            if (available>65) {
                float inverse= (ceiling-34.0f)/available;
                Feed=34.0f+(Target+0.035f*Change*CAR_CONTROL_HZ)*(.15f*3.65f+.85f*inverse);
                if (Feed<0) Feed=0;
            }
        }
#endif
        if (Feed > ceiling) Feed = ceiling;
        Loop->Pid.OutMin = -Feed;
        Loop->Pid.OutMax = ceiling-Feed;
        return (uint16_t)(Feed+PID_Calc(&Loop->Pid,Target,Rpm));
    }
#endif
    return (uint16_t)PID_Calc(&Loop->Pid, Target, Rpm);
}

static CarFault_t CheckWheel(Wheel_t Wheel, int32_t Delta, uint16_t Duty)
{
    WheelControl_t *Loop = &Control[Wheel];

    if (Duty >= STALL_PWM && Delta == 0)
    {
        if (++Loop->StallTicks >= STALL_TICKS) return CAR_FAULT_NO_ENCODER_PULSES;
    }
    else
    {
        Loop->StallTicks = 0u;
    }

    if (Duty >= REVERSE_PWM && Status.Wheel[Wheel].Rpm < REVERSE_RPM)
    {
        if (++Loop->ReverseTicks >= REVERSE_TICKS) return CAR_FAULT_ENCODER_DIRECTION;
    }
    else
    {
        Loop->ReverseTicks = 0u;
    }
    return CAR_FAULT_NONE;
}

static void TrackLine(const int32_t Delta[WHEEL_COUNT])
{
    Wheel_t Wheel;
    uint16_t Duty[WHEEL_COUNT];
    float Turn;
    CarFault_t Fault;
#ifdef LINECAR_10CH_4IN
    float SpeedKp = CAR_SPEED_KP, SpeedKi = CAR_SPEED_KI;
#endif

    if (!Status.GrayFresh)
    {
        StopOutputs(CAR_GRAY_TIMEOUT);
        return;
    }

#ifdef LINECAR_10CH_4IN
    if (Status.Course == 0u)
#endif
    {
        uint8_t onCourse=Status.LineVisible;
#if defined(LINECAR_10CH_4IN) && !defined(LINECAR_BENCH_PREVIOUS)
        if (!onCourse && Status.Stable)
            onCourse=LineTracker_Bridge(&Tracker,Status.Wheel[0].Rpm,Status.Wheel[1].Rpm);
#endif
        if (onCourse) LostTicks = 0u;
        else if (++LostTicks >= CAR_LINE_LOST_TICKS)
        {
            StopOutputs(CAR_LINE_LOST);
            return;
        }
    }

#ifdef LINECAR_10CH_4IN
    if (Status.Stable)
    {
        float Yaw, Split, Blend;
        Status.GyroUsed = Mpu6050_Yaw(Tick, &Yaw);
        if (Status.Course)
        {
            float Rpm[2] = {Status.Wheel[0].Rpm,Status.Wheel[1].Rpm}, Target[2];
            uint16_t PreviousDuty[2] = {Status.Wheel[0].Duty,Status.Wheel[1].Duty};
            HRace_Step(&Race,Rpm,PreviousDuty,Status.LineVisible,Status.LinePosition,
                       Status.GyroUsed,Yaw,Status.PacePercent,Target);
            Status.RouteStage = Race.Stage;
            if (Status.RouteSignals != Race.Signals)
            {
                Status.RouteSignalTick = Tick;
                Status.RouteSignals = Race.Signals;
            }
            if (Race.Stage == H_NO_CONTACT || Race.Stage == H_FINISHED)
            {
                StopOutputs(Race.Stage == H_FINISHED ? CAR_ROUTE_FINISHED : CAR_ROUTE_LOST);
                return;
            }
            Control[0].RequestedRpm = Target[0];
            Control[1].RequestedRpm = Target[1];
        }
        else LineTracker_Drive(&Tracker, Status.Wheel[WHEEL_LEFT].Rpm, Status.Wheel[WHEEL_RIGHT].Rpm,
                               Status.GyroUsed, Yaw,
                               &Control[WHEEL_LEFT].RequestedRpm, &Control[WHEEL_RIGHT].RequestedRpm);
        Split = Control[WHEEL_LEFT].RequestedRpm - Control[WHEEL_RIGHT].RequestedRpm;
        if (Split < 0.0f) Split = -Split;
        Blend = (Split - 0.25f * CAR_FULL_TURN_SPLIT_RPM) / (0.75f * CAR_FULL_TURN_SPLIT_RPM);
        if (Blend < 0.0f) Blend = 0.0f;
        if (Blend > 1.0f) Blend = 1.0f;
        SpeedKp += Blend * (CAR_TURN_SPEED_KP - CAR_SPEED_KP);
        SpeedKi += Blend * (CAR_TURN_SPEED_KI - CAR_SPEED_KI);
#if CAR_H_FAST_PLAN
        if (Status.Course) { SpeedKp = 1.60f; SpeedKi = 9.00f; }
#else
        if (Status.Course) { SpeedKp=2.0f; SpeedKi=12.0f; }
#endif
#ifndef LINECAR_BENCH_PREVIOUS
        else { SpeedKp = 2.40f+Blend*1.20f; SpeedKi = 13.0f+Blend*10.0f; }
#endif
    }
    else
#endif
    if (Status.LineVisible)
    {
        Turn = CAR_STEER_GAIN_RPM * Status.LinePosition;
        if (Turn > CAR_BASE_RPM)        Turn = CAR_BASE_RPM;
        else if (Turn < -CAR_BASE_RPM) Turn = -CAR_BASE_RPM;
        Control[WHEEL_LEFT].RequestedRpm  = CAR_BASE_RPM + Turn;
        Control[WHEEL_RIGHT].RequestedRpm = CAR_BASE_RPM - Turn;
    }

    for (Wheel = WHEEL_LEFT; Wheel < WHEEL_COUNT; ++Wheel)
    {
#ifdef LINECAR_10CH_4IN
        Control[Wheel].Pid.Kp = SpeedKp;
        Control[Wheel].Pid.Ki = SpeedKi;
#endif
        Duty[Wheel] = UpdateSpeedPid(Wheel);
        Fault = CheckWheel(Wheel, Delta[Wheel], Duty[Wheel]);
        if (Fault != CAR_FAULT_NONE)
        {
            Status.Fault = Fault;
            Status.FaultWheel = Wheel;
            StopOutputs(CAR_FAULT);
            return;
        }
    }

    for (Wheel = WHEEL_LEFT; Wheel < WHEEL_COUNT; ++Wheel)
    {
        WheelDrive_SetDuty(Wheel, Duty[Wheel]);
        Status.Wheel[Wheel].Duty = Duty[Wheel];
    }
}

#if defined(LINECAR_SIM)
void Car_SimTick(void)
#elif defined(LINECAR_MSPM0)
void SysTick_Handler(void)
#else
void TIM4_IRQHandler(void)
#endif
{
    Wheel_t Wheel;
    int32_t Count, Delta[WHEEL_COUNT];
#if defined(LINECAR_10CH_4IN) && !defined(LINECAR_SIM)
    uint32_t entryCount;
#endif

#if !defined(LINECAR_MSPM0) && !defined(LINECAR_SIM)
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != SET) return;
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
#endif
#if defined(LINECAR_10CH_4IN) && !defined(LINECAR_SIM)
#if defined(LINECAR_MSPM0)
    (void)SysTick->CTRL; /* clear COUNTFLAG from the interrupt that brought us here */
    entryCount=SysTick->VAL;
#else
    entryCount=TIM4->CNT;
#endif
#endif
    ++Tick;
#ifdef LINECAR_10CH_4IN
    Status.SampleTick = Tick;
#endif

    for (Wheel = WHEEL_LEFT; Wheel < WHEEL_COUNT; ++Wheel)
    {
        Count = WheelEncoder_Count(Wheel);
        Delta[Wheel] = (int32_t)((uint32_t)Count - (uint32_t)Status.Wheel[Wheel].Count);
        Status.Wheel[Wheel].Count = Count;
        Status.Wheel[Wheel].Rpm = WheelEncoder_Rpm(Wheel, Delta[Wheel]);
    }
    UpdateGrayStatus();
    Grayscale_Request();

    if (Status.Mode == CAR_TRACKING)
    {
        TrackLine(Delta);
    }
    else if (Status.Mode == CAR_WHEEL_TEST)
    {
        if (TestTicksRemaining == 0u)
        {
            StopOutputs(CAR_IDLE);
        }
        else
        {
            --TestTicksRemaining;
            WheelDrive_SetDuty(TestWheel, CAR_TEST_PWM);
            Status.Wheel[TestWheel].Duty = CAR_TEST_PWM;
        }
    }
    else if (Status.Mode == CAR_BOOT && --BootTicksRemaining == 0u)
    {
        Status.Mode = CAR_IDLE;
    }
#if defined(LINECAR_10CH_4IN) && !defined(LINECAR_SIM)
    {
        uint32_t elapsed, missed;
#if defined(LINECAR_MSPM0)
        const uint32_t period=SysTick->LOAD+1u;
        uint32_t endCount=SysTick->VAL;
        missed=(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)!=0u || endCount>entryCount;
        elapsed=(entryCount + (missed ? period : 0u) - endCount)/32u; /* 32 MHz */
#else
        uint32_t endCount=TIM4->CNT;
        missed=(TIM4->SR & TIM_SR_UIF)!=0u || endCount<entryCount;
        elapsed=endCount+(missed ? TIM4->ARR+1u : 0u)-entryCount; /* 1 MHz timer */
#endif
        Status.ControlLastUs=elapsed;
        if (elapsed>Status.ControlPeakUs) Status.ControlPeakUs=elapsed;
        if (missed) ++Status.ControlDeadlineMisses;
    }
#endif
}
