#ifndef LINECAR_SIM_FIELD_H
#define LINECAR_SIM_FIELD_H
#include "chassis.h"
#include <stdio.h>

typedef struct {
    uint32_t seed;
    unsigned opticalDelay, encoderDelay, frame;
    double barYaw, barShift, gyroGain, gyroDrift, vibration, resistance, sag;
    double patchX, patchY, patchWidth, patchHeight, patchAngle;
    double initialSupply;
    double previousCount[2];
    uint16_t previousMask[2];
    int primed;
} Field;

void Field_Init(Field *f,ChassisParams *p,unsigned seed);
void Field_NewSession(Field *f,ChassisParams *p,uint32_t seed);
uint32_t Field_MixSeed(uint32_t value);
void Field_Bar(const Field *f,double *x,double *y,double *angle,double lead);
uint16_t Field_Optics(Field *f,uint16_t raw);
void Field_Encoders(Field *f,double counts[2]);
double Field_Gyro(const Field *f,double rateDps,unsigned tick,double dt);
double Field_Voltage(Field *f,const ChassisParams *p,const ChassisState *body,
                     const uint16_t duty[2],double openCircuit,double dt);
double Field_Surface(const Field *f,double x,double y,double reduced);
void Field_Report(FILE *out,const Field *f,const ChassisParams *p);
#endif
