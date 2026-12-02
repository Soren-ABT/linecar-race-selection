#ifndef LINECAR_ODOMETRY_FIT_H
#define LINECAR_ODOMETRY_FIT_H
#include <stddef.h>

/* Nominal wheel travel comes from the two encoder counts. The other two
 * columns are independent observations of the axle's path and heading.
 * Metres, radians and right-positive yaw throughout. */
typedef struct {
    double left, right, arc, yaw;
} OdomMeasurement;

typedef struct {
    double distanceScale, turnScale, bias, track;
    double rmsDistance, rmsYaw;
    unsigned consistent;
} OdomEstimate;

int Odom_Fit(const OdomMeasurement *rows,size_t count,double nominalTrack,OdomEstimate *fit);
#endif
