#ifndef LINECAR_SIM_HCOURSE_H
#define LINECAR_SIM_HCOURSE_H
#include <stdint.h>

/* Ground-truth course and referee only. World coordinates are metres. */
typedef struct {
    unsigned gates, arcSample, signals, chordSamples, betweenArcSamples;
    int offPaint;
    double signalMiss, chordPeak, chordSumSquared;
} HJudge;

uint16_t HCourse_Optical(double x, double y, double heading, double lead, double pitch, double width);
double HCourse_PointMiss(double x, double y, double c, double s, unsigned vertex);
/* Union of body-fixed rectangles. Axle centre is the origin. Positive X is
 * forward and positive Y is right. The input CSV uses millimetres. */
int HCourse_LoadOutline(const char *file);
void HCourse_OutlineSize(double *lengthMm,double *widthMm);
void HCourse_TestOutline(void);
unsigned HCourse_Gates(unsigned task);
void HCourse_JudgeTask(HJudge *judge,double x,double y,double heading,double width,
                       unsigned signals,unsigned task);
void HCourse_Judge(HJudge *judge, double x, double y, double heading, double width,
                   unsigned signals, unsigned laps);
#endif
