#ifndef LINECAR_H_RACE_H
#define LINECAR_H_RACE_H

#include <stdint.h>
#include "HNav.h"

typedef enum { H_LINE=0, H_TASK1, H_TASK2, H_TASK3, H_TASK4 } HTask_t;
typedef enum { H_CROSS, H_ARC, H_STOPPING, H_FINISHED, H_NO_CONTACT } HStage_t;

/* Local half-course coordinates in mm: diagonal departure at (0,0), arrival
 * at (1000,800), arc exit at (1000,0). The other half is its mirror image. */
typedef struct {
    float X, Y, Heading, Along, LastOffset;
    float Hyp[21], HypTravel, HypAngle, HypScale, LastBase;
    unsigned HypReady;
    float SmoothWheel[2], SmoothDuty[2];
    float WheelLimit[2], LastRpm[2];
    HNav Nav;
    float YawRate, UnseenMm, OpticalRate;
    unsigned HaveOffset, EntryNotice;
    unsigned StageTicks, BlankTicks, PaintTicks, StillTicks;
    HTask_t Task;
    float confidenceLoss, priorEntryLoad, recentGyro; /* unitless, 0..1 */
    float paintHistory[5][3], recentPaintX, recentPaintY; /* x, y and distance since reading, in mm */
    unsigned paintHistoryCount, haveRecentPaint;
    float straightStopMm, filteredWheelYaw;
    unsigned hadGyro;
    float entryTrim[2], firstHit;  /* mm in each mirrored diagonal frame */
    uint8_t Half, Laps, Signals;
    HStage_t Stage;
} HRace_t;

void HRace_StartTask(HRace_t *race, HTask_t task);
void HRace_Start(HRace_t *race, uint8_t laps);
void HRace_Step(HRace_t *race, const float rpm[2], const uint16_t duty[2],
                uint8_t visible, float linePosition, uint8_t gyroValid, float rightDps,
                uint8_t pace, float target[2]);

#endif
