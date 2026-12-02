#ifndef LINECAR_SIM_CHASSIS_H
#define LINECAR_SIM_CHASSIS_H

#include <stdint.h>

/* SI units. Body axes are forward and right, yaw is positive in a right turn.
 * The driven axle is the geometry origin; a rear caster has negative casterX. */
typedef struct {
    double mass, cgX, cgY, cgHeight, casterX, track, radius, yawInertia;
    double wheelInertia, stallTorque, freeOmega[2];
    double grip, driveRolling, casterRolling, patchFactor;
    double radiusMismatch;           /* Left/right radius multipliers are 1 +/- this fraction. */
    double casterTrail, swivelInertia, swivelDamping, initialCasterAngle;
    double casterY;                 /* Lateral contact offset with the fork straight. */
    double detectorLead, detectorPitch;  /* Measured optical row geometry, metres. */
} ChassisParams;

typedef struct {
    double x, y, heading;       /* World pose of the centre of mass. */
    double vx, vy, yawRate;     /* World linear velocity and body yaw rate. */
    double axBody, ayBody;      /* Inertial acceleration expressed in body axes. */
    double omega[2], wheelAngle[2];
    double casterHeading, casterRate; /* World angles and angular rate, rad and rad/s. */
} ChassisState;

typedef struct {
    double normal[3];           /* Left drive, right drive, passive caster, in N. */
    double fx[3], fy[3];
    unsigned gripLimited;       /* Bit i set when that tire's force hit its limit. */
} ChassisContact;

#define CHASSIS_G 9.80665

void Chassis_Init(const ChassisParams *p, ChassisState *s, double axleX, double axleY, double heading);
void Chassis_Axle(const ChassisParams *p, const ChassisState *s, double *x, double *y);
void Chassis_CasterContact(const ChassisParams *p,const ChassisState *s,double *x,double *y);
int Chassis_ContactLoads(const ChassisParams *p,const ChassisState *s,double normal[3]);
int Chassis_Loads(const ChassisParams *p, double axBody, double ayBody, double normal[3]);
/* Returns zero at first loss of support. The planar model ends at that event. */
int Chassis_Step(const ChassisParams *p, ChassisState *s, const uint16_t duty[2],
                 const double roadFactor[3], double voltageScale, double dt, ChassisContact *contact);

#endif
