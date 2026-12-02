#ifndef LINECAR_H_NAV_H
#define LINECAR_H_NAV_H

#include <stdint.h>

/* Metres and radians internally. Coordinates are mirrored after each half lap. */
enum { HNAV_X, HNAV_Y, HNAV_HEADING, HNAV_DISTANCE_SCALE, HNAV_TURN_SCALE,
       HNAV_LEAD, HNAV_WHEEL_BIAS, HNAV_N };

typedef struct {
    float state[HNAV_N], cov[HNAV_N][HNAV_N];
    float sinceUpdate, wheelWindow, gyroWindow, distanceWindow;
    unsigned windowTicks;
    unsigned calibrated;
} HNav;

void HNav_Start(HNav *nav, float heading);
int HNav_ValidPrior(int distancePermille,int turnPermille,int biasMradPerM);
void HNav_UsePrior(HNav *nav,int distancePermille,int turnPermille,int biasMradPerM);
int HNav_ParsePrior(const char *text,int values[3]);
float HNav_Predict(HNav *nav, float distanceMm, float wheelRadians, int gyroValid,
                   float gyroRadians, float side);
void HNav_Paint(HNav *nav, float offsetMm, int entry, float latencyTravelM);
void HNav_ReflectY(HNav *nav);
void HNav_HeadingFix(HNav *n,float measured,float sigma);
void HNav_Exit(HNav *nav, float offsetMm, float travelSincePaintMm);

#endif
