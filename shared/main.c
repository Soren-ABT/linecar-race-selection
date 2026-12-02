#include "CarPlatform.h"
#include "Car.h"
#include "Grayscale.h"
#include "Serial.h"
#include <string.h>
#ifdef LINECAR_10CH_4IN
#include "Mpu6050.h"

static void ButtonInit(void)
{
#ifdef LINECAR_MSPM0
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM40, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_clearPins(GPIOA,DL_GPIO_PIN_0);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM1);
    DL_GPIO_enableOutput(GPIOA,DL_GPIO_PIN_0);
#else
    GPIO_InitTypeDef Pin;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    Pin.GPIO_Pin = GPIO_Pin_5;
    Pin.GPIO_Mode = GPIO_Mode_IPU;
    Pin.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &Pin);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_ResetBits(GPIOA,GPIO_Pin_0);
    Pin.GPIO_Pin = GPIO_Pin_0;
    Pin.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA,&Pin);
#endif
}

static void ServiceAccessories(uint32_t Now)
{
    static uint32_t LastTick;
    static int32_t Previous[WHEEL_COUNT];
    static uint8_t History, Armed;
    CarStatus_t State;
    uint8_t Released, Stationary;
    if (Now == LastTick) return;
    LastTick = Now;
    Car_GetStatus(&State);
    Stationary = State.Mode != CAR_TRACKING && State.Mode != CAR_WHEEL_TEST &&
        State.Wheel[0].Count == Previous[0] && State.Wheel[1].Count == Previous[1];
    Previous[0] = State.Wheel[0].Count;
    Previous[1] = State.Wheel[1].Count;
    uint8_t notice = State.RouteSignals && (State.Mode == CAR_TRACKING || State.Mode == CAR_ROUTE_FINISHED)
        && Now-State.RouteSignalTick < CAR_CONTROL_HZ/8u;
#ifdef LINECAR_MSPM0
    if (notice) DL_GPIO_setPins(GPIOA,DL_GPIO_PIN_0);
    else DL_GPIO_clearPins(GPIOA,DL_GPIO_PIN_0);
    Released = DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_18) != 0u;
#else
    GPIO_WriteBit(GPIOA,GPIO_Pin_0,notice ? Bit_SET : Bit_RESET);
    Released = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_5);
#endif
    History = (uint8_t)(((History << 1) | Released) & 7u);
    if (History == 7u) Armed = 1u;
    if (Armed && History == 0u)
    {
        Armed = 0u;
        if (State.Mode == CAR_TRACKING || State.Mode == CAR_WHEEL_TEST) Car_Stop();
        else Car_Start();
    }
    Mpu6050_Service(Now, Stationary);
}

static void PrintImu(void)
{
    static char *const Names[] = {"OFF","SEARCH","WARMUP","CALIBRATING","READY"};
    float Yaw;
    Serial_SendString(Names[Mpu6050_State()]);
    if (Mpu6050_Yaw(Car_GetTick(), &Yaw))
    {
        Serial_SendString("  yaw-right deg/s=");
        Serial_SendFloat1(Yaw);
    }
    Serial_SendString("\r\n");
}
#endif

static void HandleCommand(const char *Command);
static void PrintStatus(const CarStatus_t *Status);

int main(void)
{
    char Command[40];
    CarStatus_t Status;
    CarMode_t PreviousMode = CAR_BOOT;
    uint32_t LastReport = 0u;
    uint32_t Now;

#ifdef LINECAR_MSPM0
    MspBoard_Init();
#else
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
#endif
    Car_Init();
    Serial_Init();
#ifdef LINECAR_10CH_4IN
    ButtonInit();
    Mpu6050_Enable(1u, Car_GetTick());
#ifdef LINECAR_MSPM0
    Serial_SendString("READY LineCar10 MSPM0G3507\r\n");
#else
    Serial_SendString("READY LineCar10 STM32F103\r\n");
#endif
    Serial_SendString("run stop gray e left right c imu algo stable/classic pace 40..100 route line/h1/h2/h3/h4\r\n");
#else
    Serial_SendString("READY  run stop gray e left right c ?\r\n");
#endif

    for (;;)
    {
        if (Serial_GetLine(Command, sizeof(Command))) HandleCommand(Command);

        Now = Car_GetTick();
#ifdef LINECAR_10CH_4IN
        ServiceAccessories(Now);
#endif
        if (Now - LastReport >= CAR_CONTROL_HZ / 10u)
        {
            LastReport = Now;
            Car_GetStatus(&Status);
            if (Status.Mode != PreviousMode || Status.Mode == CAR_TRACKING ||
                Status.Mode == CAR_WHEEL_TEST)
            {
                PrintStatus(&Status);
            }
            PreviousMode = Status.Mode;
        }
    }
}

static void PrintStatus(const CarStatus_t *Status)
{
    static char *const ModeName[] =
    {
        "BOOT", "IDLE", "TRACK", "TEST", "LINE_LOST", "GRAY_TIMEOUT", "FAULT"
#ifdef LINECAR_10CH_4IN
        , "ROUTE_DONE", "ROUTE_LOST"
#endif
    };
    Wheel_t Wheel;

    Serial_SendString(ModeName[Status->Mode]);
#ifdef LINECAR_10CH_4IN
    Serial_SendString(Status->Stable ? " stable" : " classic");
    if (Status->Stable)
    {
        Serial_SendByte(' ');
        Serial_SendNumber(Status->PacePercent);
        Serial_SendByte('%');
    }
    if (Status->GyroUsed) Serial_SendString(" gyro");
    Serial_SendString(" loop_peak_us=");
    Serial_SendNumber(Status->ControlPeakUs);
    Serial_SendString(" missed_ticks=");
    Serial_SendNumber(Status->ControlDeadlineMisses);
    if (Status->Course!=H_LINE)
    {
        static char *const stages[] = {"cross","arc","stopping","finish","lost"};
        Serial_SendString(" H"); Serial_SendNumber(Status->Course); Serial_SendString(" ");
        Serial_SendString(stages[Status->RouteStage]);
        Serial_SendString(" signals=");
        Serial_SendNumber(Status->RouteSignals);
        Serial_SendString(" route_ms=");
        Serial_SendNumber((int32_t)(Status->RouteElapsedTicks * (1000u / CAR_CONTROL_HZ)));
    }
    Serial_SendString(" t10ms=");
    Serial_SendNumber((int32_t)Status->SampleTick);
    Serial_SendString(" pos=");
    if (Status->LineVisible) Serial_SendFloat1(Status->LinePosition);
    else Serial_SendByte('?');
#endif
    if (Status->Fault != CAR_FAULT_NONE)
    {
        Serial_SendString(Status->FaultWheel == WHEEL_LEFT ? " L" : " R");
        Serial_SendString(Status->Fault == CAR_FAULT_NO_ENCODER_PULSES ? " NO_PULSES" : " ENC_DIR");
    }
    for (Wheel = WHEEL_LEFT; Wheel < WHEEL_COUNT; ++Wheel)
    {
        Serial_SendString(Wheel == WHEEL_LEFT ? "  L=" : "  R=");
        Serial_SendFloat1(Status->Wheel[Wheel].TargetRpm);
        Serial_SendByte('/');
        Serial_SendFloat1(Status->Wheel[Wheel].Rpm);
        Serial_SendString("rpm PWM=");
        Serial_SendNumber(Status->Wheel[Wheel].Duty);
        Serial_SendString(" CNT=");
        Serial_SendNumber(Status->Wheel[Wheel].Count);
    }
    Serial_SendString("\r\n");
}

static void PrintGray(const CarStatus_t *Status)
{
    uint8_t Channel;

    if (!Status->GrayFresh)
    {
        Serial_SendString("GRAY_TIMEOUT\r\n");
        return;
    }
    Serial_SendString("D1..D");
    Serial_SendNumber(GRAY_CHANNELS);
    Serial_SendByte('=');
    for (Channel = 0u; Channel < GRAY_CHANNELS; ++Channel)
    {
        Serial_SendByte((Status->GrayBits & (1u << Channel)) != 0u ? '1' : '0');
    }
    if (Status->LineVisible)
    {
        Serial_SendString(" POS=");
        Serial_SendFloat1(Status->LinePosition);
    }
    else
    {
        Serial_SendString(" NO_LINE");
    }
#ifdef LINECAR_10CH_4IN
    if (Status->Ambiguous) Serial_SendString(" AMBIGUOUS");
#endif
    Serial_SendString("\r\n");
}

static void HandleCommand(const char *Command)
{
    CarStatus_t Status;

    if      (strcmp(Command, "run") == 0)   Car_Start();
    else if (strcmp(Command, "stop") == 0)  Car_Stop();
    else if (strcmp(Command, "left") == 0)  Car_TestWheel(WHEEL_LEFT);
    else if (strcmp(Command, "right") == 0) Car_TestWheel(WHEEL_RIGHT);
    else if (strcmp(Command, "c") == 0)     Car_ClearFault();
#ifdef LINECAR_10CH_4IN
    else if (!strcmp(Command,"route line") || (!strncmp(Command,"route h",7) &&
             Command[7]>='1' && Command[7]<='4' && Command[8]=='\0'))
    {
        HTask_t course=Command[6]=='l' ? H_LINE : (HTask_t)(Command[7]-'0');
        if (!Car_SelectCourse(course)) Serial_SendString("STOP first or clear fault\r\n");
    }
    else if (!strcmp(Command,"odom") || !strncmp(Command,"odom ",5))
    {
        int p[3]={0};
        if (Command[4] && strcmp(Command+5,"clear") && !HNav_ParsePrior(Command+5,p)) {
            Serial_SendString("Use odom D_permille W_permille B_mrad_per_m or odom clear\r\n");
            return;
        }
        if (Command[4] && !Car_SetOdometry(p[0],p[1],p[2])) {
            Serial_SendString("STOP first or clear fault\r\n"); return;
        }
        Car_GetStatus(&Status);
        if (!Status.OdomDistance) Serial_SendString("odom off\r\n");
        else {
            Serial_SendString("odom "); Serial_SendNumber(Status.OdomDistance); Serial_SendByte(' ');
            Serial_SendNumber(Status.OdomTurn); Serial_SendByte(' ');
            Serial_SendNumber(Status.OdomBias); Serial_SendString("\r\n");
        }
        return;
    }
    else if (strcmp(Command, "imu") == 0 || strcmp(Command, "imu on") == 0 ||
             strcmp(Command, "imu off") == 0)
    {
        if (Command[3] != '\0') Mpu6050_Enable(strcmp(Command, "imu on") == 0, Car_GetTick());
        PrintImu();
        return;
    }
    else if (strcmp(Command, "algo stable") == 0 || strcmp(Command, "algo classic") == 0)
    {
        if (!Car_SetTrackingMode(strcmp(Command, "algo stable") == 0))
            Serial_SendString("STOP first or clear fault\r\n");
    }
    else if (strncmp(Command, "pace ", 5) == 0)
    {
        const char *Digit = Command + 5;
        unsigned Percent = 0u;
        while (*Digit >= '0' && *Digit <= '9' && Percent <= 100u)
            Percent = Percent * 10u + (unsigned)(*Digit++ - '0');
        if (*Digit != '\0' || Percent > 100u || !Car_SetPace((uint8_t)Percent))
            Serial_SendString("Use pace 40..100 while stopped in stable mode\r\n");
    }
#endif
    else if (strcmp(Command, "gray") == 0)
    {
        Car_GetStatus(&Status);
        PrintGray(&Status);
        return;
    }
    else if (strcmp(Command, "e") != 0 && strcmp(Command, "?") != 0)
    {
        Serial_SendString("Commands  run stop gray e left right c ?");
#ifdef LINECAR_10CH_4IN
        Serial_SendString(" imu [on/off] algo stable/classic pace 40..100 route line/h1/h2/h3/h4");
#endif
        Serial_SendString("\r\n");
        return;
    }
    Car_GetStatus(&Status);
    PrintStatus(&Status);
}
