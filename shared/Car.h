#ifndef LINE_CAR_H
#define LINE_CAR_H

#include <stdint.h>
#include "CarConfig.h"
#ifdef LINECAR_10CH_4IN
#include "HRace.h"
#endif

typedef enum
{
    CAR_BOOT,
    CAR_IDLE,
    CAR_TRACKING,
    CAR_WHEEL_TEST,
    CAR_LINE_LOST,
    CAR_GRAY_TIMEOUT,
    CAR_FAULT
#ifdef LINECAR_10CH_4IN
    , CAR_ROUTE_FINISHED, CAR_ROUTE_LOST
#endif
} CarMode_t;

typedef enum
{
    CAR_FAULT_NONE,
    CAR_FAULT_NO_ENCODER_PULSES,
    CAR_FAULT_ENCODER_DIRECTION
} CarFault_t;

typedef struct
{
    int32_t Count;
    float Rpm;
    float TargetRpm;
    uint16_t Duty;
} CarWheelStatus_t;

typedef struct
{
    CarMode_t Mode;
    CarFault_t Fault;
    Wheel_t FaultWheel;
    CarWheelStatus_t Wheel[WHEEL_COUNT];
    uint16_t GrayBits;
    uint8_t GrayFresh;
    uint8_t LineVisible;
    float LinePosition;
#ifdef LINECAR_10CH_4IN
    uint32_t SampleTick;
    uint8_t Stable;
    uint8_t PacePercent;
    uint8_t Ambiguous;
    uint8_t GyroUsed;
    HTask_t Course;
    int16_t OdomDistance, OdomTurn, OdomBias;
    uint8_t RouteLaps, RouteSignals;
    HStage_t RouteStage;
    uint32_t RouteSignalTick, RouteStartTick, RouteElapsedTicks;
    uint32_t ControlLastUs, ControlPeakUs, ControlDeadlineMisses;
#endif
} CarStatus_t;

void Car_Init(void);
void Car_Start(void);
void Car_Stop(void);
void Car_TestWheel(Wheel_t Wheel);
void Car_ClearFault(void);
#ifdef LINECAR_10CH_4IN
uint8_t Car_SetTrackingMode(uint8_t Stable);
uint8_t Car_SetPace(uint8_t Percent);
uint8_t Car_SelectCourse(HTask_t course);
uint8_t Car_SetOdometry(int distancePermille,int turnPermille,int biasMradPerM);
uint8_t Car_SetRoute(uint8_t Laps); /* 0 = continuous line; 1 = H3; 4 = H4. */
#if defined(LINECAR_SIM)
const HRace_t *Car_SimRace(void);
#endif
#endif
uint32_t Car_GetTick(void);
void Car_GetStatus(CarStatus_t *Status);

#endif
