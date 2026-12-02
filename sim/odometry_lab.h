#ifndef LINECAR_ODOMETRY_LAB_H
#define LINECAR_ODOMETRY_LAB_H
#include "chassis.h"
#include "odometry_fit.h"
#include <stdio.h>

int OdomLab_Measure(const ChassisParams *vehicle,unsigned seed,double nominalDiameter,
                    double nominalTrack,const double countsPerRev[2],FILE *log,OdomEstimate *estimate);
void OdomLab_Test(void);
#endif
