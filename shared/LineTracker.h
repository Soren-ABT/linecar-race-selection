#ifndef LINE_CAR_TRACKER_H
#define LINE_CAR_TRACKER_H

#include <stdint.h>

#define LINE_ARC_POINTS 6u

typedef struct
{
    float ForwardMm;
    float RightMm;
    uint8_t AgeTicks;
} LinePoint_t;

typedef struct
{
    float GapTravel, GapYaw, GapRatio;
    uint16_t Pattern;
    uint8_t RecentGood, GapAge, Bridge;
    float LastPosition;
    float FilteredPosition;
    float PositionRate;
    float PendingPosition;
    float CruiseRpm;
    float Pace;
    float LastTurnRpm;
    float TurnLoad, LastRatio;
    float TravelSinceSampleMm;
    LinePoint_t Points[LINE_ARC_POINTS];
    uint8_t PointCount;
    uint8_t HasPosition;
    uint8_t PendingJump;
    uint8_t MissingTicks;
    uint8_t Ambiguous;
} LineTracker_t;

void LineTracker_Reset(LineTracker_t *Tracker, uint8_t PacePercent);
/* Bit 0 is D1; a set bit denotes line colour, independent of electrical polarity. */
uint8_t LineTracker_Observe(LineTracker_t *Tracker, uint16_t OnLine, float *Position);
uint8_t LineTracker_Bridge(LineTracker_t *tracker,float left,float right);
void LineTracker_Drive(LineTracker_t *Tracker, float LeftRpm, float RightRpm,
                       uint8_t GyroValid, float RightYawDps, float *LeftTarget, float *RightTarget);

#endif
