/* Closed-loop desktop bench. Car.c, LineTracker.c, Mpu6050.c and PID.c are the
 * production sources. Only sensor/actuator I/O and robot dynamics are simulated. */
#include "Car.h"
#include "CarPlatform.h"
#include "Grayscale.h"
#include "LineTracker.h"
#include "Mpu6050.h"
#include "MpuBus.h"
#include "WheelDrive.h"
#include "WheelEncoder.h"
#include "chassis.h"
#include "hcourse.h"
#include "printed_track.h"
#include "field.h"
#include "floor_grid.h"
#include "odometry_lab.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define STEP .003
#define DT (1.0 / CAR_CONTROL_HZ)
#define MASK ((1u << GRAY_CHANNELS) - 1u)
#define PHYSICS_STEPS 10
void TestChassis(void);
typedef enum { STRAIGHT, SLALOM, HAIRPIN, NOISE, MIXED, CHICANE, TIGHTENING, COURSE_COUNT, PRINTED=COURSE_COUNT } Course;
static const char *const Names[] = {"straight", "slalom", "hairpin", "false_marks", "mixed_slip",
                                    "chicane", "tightening_sag"};
static Point Path[22000];
static PrintedTrack Printed;
static FILE *lineTrace;
static int fieldEnabled;
static int mixedPopulation;
static int replicate;
static int casterModel;
static void selectCaster(ChassisParams *p)
{
    if (casterModel==1) p->casterTrail=p->swivelInertia=p->swivelDamping=p->initialCasterAngle=0;
    if (casterModel==2 && p->casterTrail==0) {
        p->casterTrail=.013; p->swivelInertia=.000010; p->swivelDamping=.00025;
    }
}
static unsigned plantSeed(unsigned run)
{
    return mixedPopulation ? Field_MixSeed(run+0x36ad5471u) : run;
}

static uint32_t sessionSeed(uint32_t plant)
{
    return Field_MixSeed(plant ^ (0xc4ceb9feu+0x9e3779b9u*(uint32_t)replicate));
}

static double placement(uint32_t id,uint32_t channel,double radius)
{
    return radius*((Field_MixSeed(id+channel)>>8)/8388608.0-1);
}

static void reportPlant(FILE *out,const ChassisParams *p,unsigned id)
{
    fprintf(out,",plant_seed=%u,track_mm=%.3f,diameter_mm=%.3f,free_left_rpm=%.2f,"
            "free_right_rpm=%.2f,stall_torque_Nm=%.4f,caster_y_mm=%.3f,caster_type=%s,replicate=%d,"
            "detector_lead_mm=%.3f,detector_pitch_mm=%.3f",
            id,p->track*1000,p->radius*2000,p->freeOmega[0]*(60/(2*PI)),
            p->freeOmega[1]*(60/(2*PI)),p->stallTorque,p->casterY*1000,
            p->casterTrail>0 ? "swivel" : "ball",replicate,p->detectorLead*1000,p->detectorPitch*1000);
}
static int practiceCalibration, manualPrior[3];
static Point Slick[200], SlickMin, SlickMax;
static int SlickCount;
static int PathSize, Finish;
static uint16_t LineMask, Duty[2];
static double Ticks[2], YawDps;
static uint8_t Device, DataReady;
static uint8_t GrayFrameAvailable = 1u;
static uint32_t Rng;

void Grayscale_Init(void) {}
void Grayscale_Request(void) {}
static uint16_t Mirror(uint16_t bits)
{
    uint16_t reversed = 0u;
    for (unsigned i = 0; i < GRAY_CHANNELS; ++i)
        reversed |= ((bits >> i) & 1u) << (GRAY_CHANNELS - 1u - i);
    return reversed;
}
static uint16_t DetectorOrder(uint16_t bits) { return CAR_GRAY_D1_ON_LEFT ? bits : Mirror(bits); }
uint8_t Grayscale_TakeFrame(uint16_t *bits)
{
    if (!GrayFrameAvailable) return 0;
    uint16_t ordered = DetectorOrder(LineMask);
    *bits = CAR_GRAY_LINE_VALUE ? ordered : (ordered ^ MASK);
    return 1u;
}
void WheelDrive_Init(uint32_t clockHz) { (void)clockHz; Duty[0] = Duty[1] = 0; }
void WheelDrive_SetDuty(Wheel_t wheel, uint16_t duty) { Duty[wheel] = duty; }
void WheelEncoder_Init(void) { Ticks[0] = Ticks[1] = 0.0; }
int32_t WheelEncoder_Count(Wheel_t wheel) { return (int32_t)floor(Ticks[wheel]); }
static double CountsPerRev(Wheel_t w) { return 4.0 * (w == WHEEL_LEFT ? CAR_LEFT_PPR * CAR_LEFT_GEAR : CAR_RIGHT_PPR * CAR_RIGHT_GEAR); }
float WheelEncoder_Rpm(Wheel_t w, int32_t delta) { return (float)(delta * 60.0 * CAR_CONTROL_HZ / CountsPerRev(w)); }
void MpuBus_Init(void) {}
uint8_t MpuBus_Write(uint8_t a, uint8_t reg, uint8_t v) { (void)reg; (void)v; return Device != 0u && a == Device; }
uint8_t MpuBus_Read(uint8_t a, uint8_t reg, uint8_t *out, uint8_t n)
{
    int16_t raw;
    if (Device == 0u || a != Device) return 0u;
    if (reg == 0x75u && n == 1u) { *out = 0x68u; return 1u; }
    if (reg == 0x3Au && n == 1u) { *out = DataReady; return 1u; }
    if (reg != 0x47u || n != 2u) return 0u;
    raw = (int16_t)lround(120.0 + YawDps * 65.5 / CAR_GYRO_RIGHT_SIGN);
    out[0] = (uint8_t)((uint16_t)raw >> 8);
    out[1] = (uint8_t)raw;
    return 1u;
}

static double Uniform(void)
{
    Rng = Rng * 1664525u + 1013904223u;
    return (double)(Rng >> 8) / 16777216.0;
}

/* Values on the command line override individual samples. Draw every field in
 * a fixed order so changing just mass keeps the same tires, motor and start. */
typedef struct {
    double massKg, cgXmm, cgYmm, heightMm, casterXmm, grip;
    double trackMm,diameterMm,motorLeftRpm,motorRightRpm,stallNm,casterYmm;
    double leadMm,pitchMm;
} Overrides;

static double Range(double low, double high) { return low + (high - low)*Uniform(); }
static double Choose(double measured, double sampled) { return isnan(measured) ? sampled : measured; }

static void setDetectorGeometry(const Overrides *o,ChassisParams *p,double *lead,double *pitch)
{
    if (!isnan(o->leadMm)) *lead=.001*o->leadMm;
    if (!isnan(o->pitchMm)) *pitch=.001*o->pitchMm;
    p->detectorLead=*lead;
    p->detectorPitch=*pitch;
}

static ChassisParams SampleChassis(const Overrides *o, double track, double diameter, const double gain[2])
{
    ChassisParams p={0};
    p.mass = Choose(o->massKg, Range(0.65, 1.50));
    p.casterX = Choose(o->casterXmm, -Range(120, 160)) * .001;
    p.casterY = Choose(o->casterYmm,0)*.001;
    p.cgX = Choose(o->cgXmm, p.casterX * 1000 * Range(.18, .38)) * .001;
    p.cgY = Choose(o->cgYmm, Range(-12, 12)) * .001;
    p.cgHeight = Choose(o->heightMm, Range(30, 75)) * .001;
    p.grip = Choose(o->grip, Range(.45, .95));
    double gyrationRadius = Range(.062, .093);
    p.yawInertia = p.mass * gyrationRadius * gyrationRadius;
    p.wheelInertia = Range(.000060, .000140);
    p.stallTorque = Choose(o->stallNm, Range(.16, .32));
    p.driveRolling = Range(.009, .025);
    p.casterRolling = Range(.015, .045);
    p.patchFactor = Range(.20, .45);
    p.track = isnan(o->trackMm) ? track : o->trackMm*.001;
    p.radius = isnan(o->diameterMm) ? diameter*.5 : o->diameterMm*.0005;
    for (int i = 0; i < 2; ++i) {
        double rpm=Choose(i ? o->motorRightRpm : o->motorLeftRpm,gain[i]*968);
        p.freeOmega[i]=rpm*(2*PI/60);
    }
    return p;
}

static double Curvature(Course course, double s)
{
    if (s < .55 || s > 5.35 || course == STRAIGHT) return 0;
    if (course == SLALOM || course == NOISE) return 3.8 * sin(4.0 * (s - .55));
    if (course == HAIRPIN)
    {
        if (s > 1.0 && s < 1.46) return 6.8;
        if (s > 2.25 && s < 2.62) return -8.2;
        if (s > 3.2 && s < 3.78) return 5.1;
        return 0;
    }
    if (course == MIXED) return 4.9 * sin(5.2 * s + .3) + 2.8 * sin(8.5 * s);
    if (course == TIGHTENING)
    {
        /* Decreasing-radius turn, short unwind, then the opposite direction. */
        if (s >= 1.0 && s < 1.55) return 2.5 + 10.5 * (s - 1.0);
        if (s >= 1.75 && s < 2.20) return -7.6;
        if (s >= 3.12 && s < 3.69) return -2.6 - 9.6 * (s - 3.12);
        if (s >= 3.90 && s < 4.36) return 6.7;
        return 0.0;
    }
    if (s > .92 && s < 1.23) return 8.4;
    if (s > 1.34 && s < 1.67) return -8.8;
    if (s > 3.1 && s < 3.56) return 6.1;
    if (s > 3.68 && s < 4.07) return -7.3;
    return .8 * sin(2.6 * s);
}

static void MakeCourse(Course course)
{
    int i;
    double angle = 0;
    Finish = (int)((course == STRAIGHT ? 3.5 : 5.8) / STEP);
    PathSize = Finish + 75; /* Continue the stripe beyond the timing gate. */
    Path[0].x = Path[0].y = 0;
    for (i = 1; i < PathSize; ++i)
    {
        double turn = STEP * Curvature(course, (i - .5) * STEP);
        Path[i].x = Path[i-1].x + STEP * cos(angle + turn * .5);
        Path[i].y = Path[i-1].y + STEP * sin(angle + turn * .5);
        angle += turn;
    }
    /* Fixed strip on the floor. Any of the three contacts can enter or leave it. */
    SlickCount = 0;
    if (course == MIXED || course == NOISE || course == CHICANE)
    {
        double offset = (course == CHICANE ? -1 : 1) * CAR_AXLE_TRACK_MM * .0005;
        int start = (int)ceil((course == CHICANE ? 3.45 : 1.70)/STEP);
        int end = (int)floor((course == CHICANE ? 3.83 : 2.22)/STEP);
        for (i = start; i <= end; ++i)
        {
            double dx = Path[i+1].x - Path[i].x, dy = Path[i+1].y - Path[i].y;
            Point a = {Path[i].x - offset*dy/STEP, Path[i].y + offset*dx/STEP};
            if (!SlickCount) SlickMin = SlickMax = a;
            SlickMin.x = fmin(SlickMin.x, a.x); SlickMax.x = fmax(SlickMax.x, a.x);
            SlickMin.y = fmin(SlickMin.y, a.y); SlickMax.y = fmax(SlickMax.y, a.y);
            assert(SlickCount < (int)(sizeof(Slick)/sizeof(Slick[0])));
            Slick[SlickCount++] = a;
        }
    }
}

static double RoadFactor(double x, double y, double onPatch)
{
    const double halfWidth = .032;
    if (!SlickCount || x < SlickMin.x-halfWidth || x > SlickMax.x+halfWidth ||
        y < SlickMin.y-halfWidth || y > SlickMax.y+halfWidth) return 1;
    for (int i = 0; i < SlickCount; ++i)
    {
        double dx = x-Slick[i].x, dy = y-Slick[i].y;
        if (dx*dx + dy*dy <= halfWidth*halfWidth) return onPatch;
    }
    return 1;
}

/* Local arc-length window avoids switching branches at a nearby return lane. */
static int Closest(double x, double y, int previous, int back, int ahead, double *distance2)
{
    int i, best = previous;
    int first = previous > back ? previous - back : 0;
    int last = previous + ahead < PathSize ? previous + ahead : PathSize - 1;
    *distance2 = 1e12;
    for (i = first; i <= last; ++i)
    {
        double dx = Path[i].x - x, dy = Path[i].y - y, d = dx * dx + dy * dy;
        if (d < *distance2) { *distance2 = d; best = i; }
    }
    return best;
}

static uint16_t OpticalRow(double x, double y, double a, int index, double lead, double pitch, double width)
{
    int i;
    uint16_t bits = 0u;
    double co = cos(a), si = sin(a);
    for (i = 0; i < (int)GRAY_CHANNELS; ++i)
    {
        double offset = (i - (GRAY_CHANNELS - 1.0) * .5) * pitch, d2;
        Closest(x + co * lead - si * offset, y + si * lead + co * offset, index, 10, 65, &d2);
        if (d2 <= width * width * .25) bits |= (uint16_t)(1u << i);
    }
    return bits;
}

static uint16_t lineSample(Course course,Field *field,double x,double y,double angle,int index,
                           double lead,double pitch,double width)
{
    if (field) {
        Field_Bar(field,&x,&y,&angle,lead);
        uint16_t raw=course==PRINTED ? Printed_Row(&Printed,x,y,angle,0,pitch) :
                                     Floor_Row(x,y,angle,pitch,width);
        return Field_Optics(field,raw);
    }
    return course==PRINTED ? Printed_Row(&Printed,x,y,angle,lead,pitch) :
                           OpticalRow(x,y,angle,index,lead,pitch,width);
}

static uint16_t raceSample(Field *field,double x,double y,double angle,double lead,double pitch,double width)
{
    if (field) {
        Field_Bar(field,&x,&y,&angle,lead);
        return Field_Optics(field,HCourse_Optical(x,y,angle,0,pitch,width));
    }
    return HCourse_Optical(x,y,angle,lead,pitch,width);
}

typedef enum { TIME_LIMIT, AT_FINISH, LOST_LINE, LOST_SUPPORT, CONTROLLER_STOP, LEFT_ROUTE, REASON_COUNT } StopReason;
static const char *const Reasons[] = {"timeout","finish","line_lost","support_lost","controller_stop","off_course"};
typedef struct {
    int finished, samples, gyroTicks, forwardSteps;
    double seconds, sum2, pathSum2, peak, progress;
    StopReason reason;
    int physicsSteps, limitedSteps;
    ChassisParams chassis;
    Field field;
} Result;
static Result Run(Course course, unsigned seed, int mode, uint8_t pace, const Overrides *vehicle)
{
    Result out = {0};
    Field *field=vehicle && fieldEnabled ? &out.field : NULL;
    ChassisState body = {0};
    int i, wheel, index = 0, furthest = 0, gap = -1, wide = -1, offRouteTicks=0;
    double x = 0, y, angle, rpm[2] = {0,0}, gain[2], diameter, track, lead, pitch, width, tau;
    CarStatus_t state;
    Rng = 31u + seed * 35047u;
    y = (Uniform() - .5) * .026;
    angle = (Uniform() - .5) * .19;
    gain[0] = .22 + .10 * Uniform();
    gain[1] = .22 + .10 * Uniform();
    diameter = (.96 + .08 * Uniform()) * CAR_WHEEL_DIAMETER_MM * .001;
    track = (.94 + .12 * Uniform()) * CAR_AXLE_TRACK_MM * .001;
    lead = .070 + .028 * Uniform();
    pitch = .010 + .003 * Uniform();
    if (!vehicle) {
        lead=fmax(.005,lead+.001*(CAR_SENSOR_LEAD_MM-85.0));
        pitch=fmax(.002,pitch+.001*(CAR_SENSOR_PITCH_MM-12.0));
    }
    width = .018 + .006 * Uniform();
    tau = .065 + .070 * Uniform();
    if (course == MIXED || course == CHICANE) { lead *= .89; tau *= 1.25; gain[1] *= .88; }
    if (replicate) {
        uint32_t id=sessionSeed(seed);
        y=placement(id,1,.013); angle=placement(id,2,.095);
    }
    if (vehicle)
    {
        out.chassis = SampleChassis(vehicle, track, diameter, gain);
        setDetectorGeometry(vehicle,&out.chassis,&lead,&pitch);
        track=out.chassis.track; diameter=2*out.chassis.radius;
        if (field) Field_Init(field,&out.chassis,seed);
        selectCaster(&out.chassis);
        if (replicate && field) Field_NewSession(field,&out.chassis,sessionSeed(seed));
        Chassis_Init(&out.chassis, &body, x, y, angle);
    }
    Car_Init();
    Device = mode == 2 ? 0x69u : 0u;
    DataReady = 1u;
    YawDps = 0;
    Mpu6050_Enable(1u, 0u);
    for (i = 0; i < 135; ++i)
    {
        LineMask=lineSample(course,field,x,y,angle,0,lead,pitch,width);
        Car_SimTick();
        Mpu6050_Service(Car_GetTick(), 1u);
    }
    if (mode == 0) { assert(Car_SetTrackingMode(0u)); Car_SimTick(); }
    else if (pace != 100u) { assert(Car_SetPace(pace)); Car_SimTick(); }
    Car_Start();
    for (i = 0; i < (course==PRINTED ? 24000 : 8000); ++i)
    {
        double co = cos(angle), si = sin(angle), d2, s = index * STEP;
        double wheelSpeed[2], speed, yaw;
        LineMask=lineSample(course,field,x,y,angle,index,lead,pitch,width);
        if (!field && (course == NOISE || course == MIXED))
        {
            /* Spatially fixed parallel paint spots, a short blank and a wide mark. */
            if ((s > 1.15 && s < 1.30) || (s > 3.0 && s < 3.22)) LineMask |= 0x300u;
            if (s > 4.05 && s < 4.25) LineMask |= 3u;
            if (s > 2.5 && gap < 0) gap = i;
            if (gap >= 0 && i - gap < 2) LineMask = 0u;
            if (s > 4.7 && wide < 0) wide = i;
            if (wide >= 0 && i - wide < 2) LineMask = MASK;
        }
        Car_SimTick();
        Mpu6050_Service(Car_GetTick(), 0u);
        Car_GetStatus(&state);
        if (lineTrace)
            fprintf(lineTrace,"%.2f,%.6f,%.6f,%.6f,%d,%.4f,%.6f,%.6f,%u,%u,%u,%.4f,%.3f,%.3f,%.3f,%.3f,%u,%u,%u\n",
                    i*DT,x,y,angle,index,(double)index/Finish,Path[index].x,Path[index].y,
                    (unsigned)LineMask,state.LineVisible,state.Ambiguous,state.LinePosition,
                    state.Wheel[0].Rpm,state.Wheel[1].Rpm,state.Wheel[0].TargetRpm,state.Wheel[1].TargetRpm,
                    Duty[0],Duty[1],(unsigned)state.Mode);
        if (state.Mode != CAR_TRACKING)
        {
            out.reason = state.Mode == CAR_LINE_LOST ? LOST_LINE : CONTROLLER_STOP;
            break;
        }
        for (wheel = 0; wheel < 2; ++wheel)
        {
            assert(Duty[wheel] <= CAR_PWM_LIMIT);
            if (mode) assert(state.Wheel[wheel].TargetRpm >= 0.0f &&
                             state.Wheel[wheel].TargetRpm <= CAR_WHEEL_MAX_RPM);
        }
        out.gyroTicks += state.GyroUsed;
        if (vehicle)
        {
            const ChassisParams *p = &out.chassis;
            double half = track * .5;
            double cx,cy;
            Chassis_CasterContact(p,&body,&cx,&cy);
            double surface[3] = {
                RoadFactor(x+si*half, y-co*half, p->patchFactor),
                RoadFactor(x-si*half, y+co*half, p->patchFactor),
                RoadFactor(x+co*cx-si*cy, y+si*cx+co*cy, p->patchFactor)
            };
            double voltage = course == TIGHTENING && s >= 1.40 && s < 3.65 ? .84 : 1.0;
            if (field) {
                voltage=Field_Voltage(field,p,&body,Duty,voltage,DT);
                surface[0]*=Field_Surface(field,x+si*half,y-co*half,p->patchFactor);
                surface[1]*=Field_Surface(field,x-si*half,y+co*half,p->patchFactor);
                surface[2]*=Field_Surface(field,x+co*cx-si*cy,y+si*cx+co*cy,p->patchFactor);
            }
            for (int sub = 0; sub < PHYSICS_STEPS; ++sub)
            {
                ChassisContact contact;
                if (!Chassis_Step(p, &body, Duty, surface, voltage, DT/PHYSICS_STEPS, &contact))
                {
                    out.reason = LOST_SUPPORT;
                    break;
                }
                ++out.physicsSteps;
                if (contact.gripLimited) ++out.limitedSteps;
            }
            if (out.reason == LOST_SUPPORT) break;
            for (wheel = 0; wheel < 2; ++wheel)
                Ticks[wheel] = body.wheelAngle[wheel] * CountsPerRev((Wheel_t)wheel) / (2*PI);
            if (field) Field_Encoders(field,Ticks);
            Chassis_Axle(p, &body, &x, &y);
            angle = body.heading;
            yaw = body.yawRate;
        }
        else
        {
            for (wheel = 0; wheel < 2; ++wheel)
            {
                double target = gain[wheel] * (Duty[wheel] > 32u ? Duty[wheel] - 32u : 0u);
                if (course == TIGHTENING && s >= 1.40 && s < 3.65) target *= .84;
                rpm[wheel] += DT * (target - rpm[wheel]) / (tau + DT);
                Ticks[wheel] += rpm[wheel] * CountsPerRev((Wheel_t)wheel) * DT / 60.0;
                wheelSpeed[wheel] = rpm[wheel] * PI * diameter / 60;
            }
            if ((course == MIXED || course == NOISE) && s > 1.7 && s < 2.22) wheelSpeed[1] *= .78;
            if (course == CHICANE && s > 3.45 && s < 3.83) wheelSpeed[0] *= .74;
            speed = .5 * (wheelSpeed[0] + wheelSpeed[1]);
            yaw = (wheelSpeed[0] - wheelSpeed[1]) / track;
            x += speed * co * DT;
            y += speed * si * DT;
            angle += yaw * DT;
        }
        YawDps = field ? Field_Gyro(field,yaw*180/PI,(unsigned)i,DT) : yaw*180/PI+.65*sin(i*.42); /* Fixed vibration. */
        index = Closest(x, y, index, 5, 12, &d2);
        out.sum2 += d2;
        if (index > furthest)
        {
            out.pathSum2 += (index - furthest) * d2;
            out.forwardSteps += index - furthest;
            furthest = index;
        }
        if (d2 > out.peak) out.peak = d2;
        ++out.samples;
        if (course==PRINTED)
        {
            offRouteTicks=d2>.075*.075 ? offRouteTicks+1 : 0;
            if (offRouteTicks>20 || d2>.14*.14) { out.reason=LEFT_ROUTE; break; }
        }
        if (index >= Finish && (course!=PRINTED || (x>=0 && fabs(y)<.04)))
        { out.finished = 1; out.reason = AT_FINISH; break; }
    }
    out.seconds = vehicle ? out.physicsSteps * (DT/PHYSICS_STEPS) : out.samples * DT;
    out.progress = (double)index / Finish;
    if (mode == 2 && out.samples>0) assert(out.gyroTicks > 0);
    else if (mode!=2) assert(out.gyroTicks==0);
    return out;
}

static void TestImu(void)
{
    unsigned tick;
    float yaw;
    Device = 0x69u; DataReady = 1u; YawDps = 0;
    Mpu6050_Enable(1u, 0);
    for (tick = 0; tick < 140; ++tick) Mpu6050_Service(tick, tick != 80u);
    assert(Mpu6050_State() == MPU_CALIBRATING);
    for (; tick < 185; ++tick) Mpu6050_Service(tick, 1u);
    YawDps = 60;
    Mpu6050_Service(tick, 0u);
    assert(Mpu6050_Yaw(tick, &yaw) && fabs(yaw - 60) < .02);
    assert(!Mpu6050_Yaw(tick + 5, &yaw));
    Device = 0u; Mpu6050_Service(++tick, 0u);
    assert(Mpu6050_State() == MPU_SEARCH && !Mpu6050_Yaw(tick, &yaw));
    Device = 0x68u; YawDps = 0; tick += 102u; Mpu6050_Service(tick, 0u);
    assert(Mpu6050_State() == MPU_SEARCH);
    for (unsigned i = 0; i < 120; ++i) Mpu6050_Service(++tick, 1u);
    assert(Mpu6050_State() == MPU_READY);
    DataReady = 0u;
    for (unsigned i = 0; i < 5; ++i) Mpu6050_Service(++tick, 0u);
    assert(Mpu6050_State() == MPU_SEARCH);
    Mpu6050_Enable(0u, tick);
    assert(Mpu6050_State() == MPU_OFF);
}

static void TestTracking(void)
{
    LineTracker_t tracker;
    CarStatus_t state;
    float pos, l, r;
    const unsigned centre = 3u << 4;
    /* Mirroring the full bar must preserve visibility and reverse steering. */
    for (unsigned bits = 0; bits <= MASK; ++bits)
    {
        LineTracker_t reversed;
        float p1, p2;
        uint8_t visible;
        LineTracker_Reset(&tracker, 100u);
        LineTracker_Reset(&reversed, 100u);
        visible = LineTracker_Observe(&tracker, (uint16_t)bits, &p1);
        assert(visible == LineTracker_Observe(&reversed, Mirror((uint16_t)bits), &p2));
        assert(fabs(p1 + p2) < 1e-5 && p1 >= -1.0f && p1 <= 1.0f);
    }
    LineTracker_Reset(&tracker, 100u);
    assert(!LineTracker_Observe(&tracker, MASK, &pos));
    assert(!LineTracker_Observe(&tracker, 3u | (3u << 8), &pos));
    assert(LineTracker_Observe(&tracker, centre, &pos) && pos == 0.0f);
    assert(LineTracker_Observe(&tracker, centre | (3u << 8), &pos) && pos == 0.0f && tracker.Ambiguous);
    assert(!LineTracker_Observe(&tracker, DetectorOrder(1u << 9), &pos));
    assert(LineTracker_Observe(&tracker, DetectorOrder(1u << 9), &pos) && pos > .9f);
    LineTracker_Drive(&tracker, 0, 0, 0, 0, &l, &r);
    assert(l > r && r >= 0.0f && l <= CAR_WHEEL_MAX_RPM);

    Car_Init();
    Mpu6050_Enable(0u, 0u);
    LineMask = centre;
    for (unsigned i = 0; i < 32; ++i) Car_SimTick();
    assert(!Car_SetPace(39u) && Car_SetPace(60u));
    Car_SimTick(); Car_Start(); Car_SimTick();
    Car_GetStatus(&state);
    assert(state.Mode == CAR_TRACKING && state.PacePercent == 60u && !Car_SetPace(80u));
    LineMask = 0u;
    for (unsigned i = 1; i < CAR_LINE_LOST_TICKS; ++i) Car_SimTick();
    Car_GetStatus(&state); assert(state.Mode == CAR_TRACKING);
    Car_SimTick(); Car_GetStatus(&state);
    assert(state.Mode == CAR_LINE_LOST && Duty[0] == 0 && Duty[1] == 0);
    LineMask = centre; Car_SimTick(); Car_GetStatus(&state);
    assert(state.Mode == CAR_LINE_LOST && !Duty[0] && !Duty[1]);
    Car_Start();
    for (unsigned i = 0; i < 160; ++i) Car_SimTick();
    Car_GetStatus(&state);
    assert(state.Mode == CAR_FAULT && state.Fault == CAR_FAULT_NO_ENCODER_PULSES);
    assert(!Duty[0] && !Duty[1]);
    Car_ClearFault(); Car_SimTick(); Car_Start();
    for (unsigned i = 0; i < 120; ++i)
    {
        Ticks[0] -= 15; Ticks[1] += 15; Car_SimTick();
    }
    Car_GetStatus(&state);
    assert(state.Mode == CAR_FAULT && state.Fault == CAR_FAULT_ENCODER_DIRECTION);
    assert(!Duty[0] && !Duty[1]);

    /* Disconnect a previously calibrated IMU during tracking. Forward encoder
     * counts and optical input stay live while the steering feedback changes. */
    Car_Init(); Device = 0x68u; DataReady = 1u; YawDps = 0;
    Mpu6050_Enable(1u, 0);
    for (unsigned i = 0; i < 120; ++i)
    {
        Car_SimTick(); Mpu6050_Service(Car_GetTick(), 1u);
    }
    Car_Start();
    for (unsigned i = 0; i < 30; ++i)
    {
        Ticks[0] += 12; Ticks[1] += 12; Car_SimTick(); Mpu6050_Service(Car_GetTick(), 0u);
    }
    Car_GetStatus(&state); assert(state.Mode == CAR_TRACKING && state.GyroUsed);
    Device = 0u;
    for (unsigned i = 0; i < 10; ++i)
    {
        Ticks[0] += 12; Ticks[1] += 12; Car_SimTick(); Mpu6050_Service(Car_GetTick(), 0u);
    }
    Car_GetStatus(&state);
    assert(state.Mode == CAR_TRACKING && !state.GyroUsed && Duty[0] && Duty[1]);
}

static int ReadNumber(const char *text, int minimum, int maximum, int *value)
{
    char *end;
    long n = strtol(text, &end, 10);
    if (end == text || *end || n < minimum || n > maximum) return 0;
    *value = (int)n;
    return 1;
}

typedef struct {
    int finished, stops[REASON_COUNT];
    double seconds, samples, sum2, peak, steps, pathSum2;
    double physicsSteps, limitedSteps;
} Totals;

static void IncludeRun(Totals *totals, const Result *r)
{
    ++totals->stops[r->reason];
    totals->physicsSteps += r->physicsSteps;
    totals->limitedSteps += r->limitedSteps;
    if (!r->finished) return;
    ++totals->finished;
    totals->seconds += r->seconds;
    totals->sum2 += r->sum2;
    totals->samples += r->samples;
    totals->pathSum2 += r->pathSum2;
    totals->steps += r->forwardSteps;
    if (r->peak > totals->peak) totals->peak = r->peak;
}

static void Report(const char *course, const char *mode, const Totals *t, int trials, int dynamics)
{
    printf("%s,%s,%d,%d,", course, mode, t->finished, trials);
    if (t->finished)
        printf("%.2f,%.2f,%.2f,%.2f", t->seconds/t->finished, 1000*sqrt(t->sum2/t->samples),
               1000*sqrt(t->peak), 1000*sqrt(t->pathSum2/t->steps));
    else printf("NA,NA,NA,NA");
    if (dynamics)
    {
        printf(",%d,%d,%d,%d,", t->stops[LOST_LINE], t->stops[LOST_SUPPORT], t->stops[TIME_LIMIT],
               t->stops[CONTROLLER_STOP]);
        if (t->physicsSteps) printf("%.2f", 100 * t->limitedSteps/t->physicsSteps);
        else printf("NA");
    }
    if (Printed.white) printf(",%d",t->stops[LEFT_ROUTE]);
    putchar('\n');
}

#ifndef LINECAR_BENCH_PREVIOUS
static void TestArcTracking(void)
{
    LineTracker_t normal, mirrored;
    float position, other, left, right, ml, mr;
    const unsigned rows[] = {0x060,0x060,0x0E0,0x0E0,0x3E0,0x3E0,0x3E0,0x360,0x360};
    LineTracker_Reset(&normal, 100u);
    LineTracker_Reset(&mirrored, 100u);
    for (unsigned i = 0; i < sizeof(rows)/sizeof(rows[0]); ++i)
    {
        assert(LineTracker_Observe(&normal, DetectorOrder(rows[i]), &position));
        assert(LineTracker_Observe(&mirrored, DetectorOrder(Mirror(rows[i])), &other));
        assert(fabs(position + other) < 1e-5);
        LineTracker_Drive(&normal, 93, 66, 1, 32, &left, &right);
        LineTracker_Drive(&mirrored, 66, 93, 1, -32, &ml, &mr);
        assert(fabs(left - mr) < .001 && fabs(right - ml) < .001);
        if (rows[i] == 0x3E0) assert(normal.Ambiguous && normal.PointCount == 0);
    }
    /* The original stripe is the left group after two stripes joined and split. */
    assert(fabs(position - 2.0/9.0) < .001);
    for (unsigned i = 0; i < 30; ++i)
    {
        assert(LineTracker_Observe(&normal, DetectorOrder(3u << 4), &position));
        LineTracker_Drive(&normal, 100, 100, 0, 0, &left, &right);
    }
    assert(normal.PointCount > 1 && normal.PointCount <= LINE_ARC_POINTS);
    assert(!LineTracker_Observe(&normal, 0, &position));
    LineTracker_Drive(&normal, 100, 100, 0, 0, &left, &right);
    assert(normal.PointCount == 0);

    LineTracker_Reset(&normal, 100u);
    normal.CruiseRpm = CAR_STRAIGHT_RPM;
    assert(LineTracker_Observe(&normal, DetectorOrder(3u << 7), &position));
    LineTracker_Drive(&normal, 0, 0, 0, 0, &left, &right);
    {
        float requestedTurn = normal.LastTurnRpm + fminf(14.0f, .20f * normal.LastTurnRpm);
        float centre=normal.CruiseRpm, turn=fminf(centre,requestedTurn);
        float scale=fminf(1.0f,CAR_WHEEL_MAX_RPM/(centre+turn));
        assert(left>0 && right>=0 && left<=CAR_WHEEL_MAX_RPM);
        assert(fabsf(left-scale*(centre+turn))<.001f && fabsf(right-scale*(centre-turn))<.001f);
    }
}

static void TestDifficultTurns(void)
{
    /* These development cases exposed false-stripe capture and late steering
     * reversal. Keep them separate from the reported evaluation seeds. */
    MakeCourse(MIXED);
    assert(Run(MIXED, 29u, 1, 100u, NULL).finished);
    assert(Run(MIXED, 62u, 2, 100u, NULL).finished);
    MakeCourse(CHICANE);
    assert(Run(CHICANE, 97u, 1, 100u, NULL).finished);
}
#endif

typedef struct {
    HJudge judge;
    double seconds, stopMm, x, y;
    ChassisParams chassis;
    Field field;
    double maxSpeed, distance, minSupport;
    unsigned gripSteps, physicsSteps;
    unsigned gyroTicks;
    OdomEstimate calibration;
    int calibrationOk;
    HStage_t stage;
    const char *outcome;
} HResult;

static const char *const HFeedback[] = {"line_baseline","halls","halls_gyro","gyro_dropout"};

static void TraceH(FILE *out, unsigned i, const CarStatus_t *state, const HResult *r,
                   const ChassisState *body, double x, double y,const uint16_t previousDuty[2])
{
    const HRace_t *race=Car_SimRace();
    const float *nav=race->Nav.state;
    double worldX=(race->Half & 1u) ? 1.0-nav[HNAV_X] : nav[HNAV_X];
    int flipY=race->Task && race->Task<=H_TASK2 && !(race->Half&1u);
    double worldY=flipY ? .8-nav[HNAV_Y] : nav[HNAV_Y];
    double yaw=(race->Half & 1u) ? PI-nav[HNAV_HEADING] : (flipY ? -nav[HNAV_HEADING] : nav[HNAV_HEADING]);
    float measuredYaw=0;
    Mpu6050_Yaw(Car_GetTick(),&measuredYaw);
    fprintf(out,"%.2f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u,%u,%u,%u,%u,%u,%u,"
            "%.5f,%.5f,%.5f,%.5f,%.9g,%.9g,%.9g,%.9g,%u,%u,%.5f,%.5f,%.5f,%.5f,"
            "%.9g,%.9g,%u,%u\n",
            i*DT,x,y,atan2(sin(body->heading),cos(body->heading)),worldX,worldY,
            atan2(sin(yaw),cos(yaw)),race->Half,(unsigned)r->stage,r->judge.gates,
            state->RouteSignals,(unsigned)LineMask,state->LineVisible,state->GyroUsed,
            nav[HNAV_DISTANCE_SCALE],nav[HNAV_TURN_SCALE],nav[HNAV_LEAD],nav[HNAV_WHEEL_BIAS],
            state->Wheel[0].Rpm,state->Wheel[1].Rpm,state->Wheel[0].TargetRpm,state->Wheel[1].TargetRpm,
            Duty[0],Duty[1],hypot(body->vx,body->vy),body->axBody,body->ayBody,r->minSupport,
            state->LinePosition,measuredYaw,previousDuty[0],previousDuty[1]);
}

static HResult RunHCourse(unsigned seed, unsigned task, int mode, uint8_t pace,
                          const Overrides *vehicle, FILE *trace,FILE *practiceLog)
{
    HResult r = {0};
    Rng = 31u + seed*35047u;
    double x = Range(-.008,.008), y = Range(-.008,.008), heading = (task<=2 ? 0 : atan2(.8,1.0))+Range(-.045,.045);
    double gain[2];
    gain[0] = Range(.22,.32); gain[1] = Range(.22,.32);
    double diameter = Range(.96,1.04)*CAR_WHEEL_DIAMETER_MM*.001;
    double track = Range(.94,1.02)*CAR_AXLE_TRACK_MM*.001;
    double lead = Range(.070,.098), pitch = Range(.010,.013), width = Range(.016,.020);
    ChassisParams p = SampleChassis(vehicle,track,diameter,gain);
    setDetectorGeometry(vehicle,&p,&lead,&pitch);
    track=p.track;
    Field *field=fieldEnabled ? &r.field : NULL;
    if (field) Field_Init(field,&p,seed);
    selectCaster(&p);
    ChassisParams practiceVehicle=p;
    if (replicate) {
        uint32_t id=sessionSeed(seed);
        x=placement(id,1,.008); y=placement(id,2,.008);
        heading=(task<=2 ? 0 : atan2(.8,1.0))+placement(id,3,.045);
        if (field) Field_NewSession(field,&p,id);
    }
    r.chassis=p;
    r.minSupport=1.0;
    ChassisState body;
    Chassis_Init(&p,&body,x,y,heading);
    double initial[3];
    Chassis_ContactLoads(&p,&body,initial);
    r.minSupport=fmin(initial[0],fmin(initial[1],initial[2]))/(p.mass*CHASSIS_G);
    Car_Init();
    Device = mode >= 2 ? 0x69u : 0u; DataReady = 1u; YawDps = 0;
    Mpu6050_Enable(1u,0);
    LineMask=raceSample(field,x,y,heading,lead,pitch,width);
    for (unsigned i=0; i<135; ++i) { Car_SimTick(); Mpu6050_Service(Car_GetTick(),1u); }
    if (mode) assert(Car_SelectCourse((HTask_t)task));
    if (mode && practiceCalibration) {
        const double counts[2]={CountsPerRev(WHEEL_LEFT),CountsPerRev(WHEEL_RIGHT)};
        r.calibrationOk=OdomLab_Measure(&practiceVehicle,seed,CAR_WHEEL_DIAMETER_MM*.001,
                        CAR_AXLE_TRACK_MM*.001,counts,practiceLog,&r.calibration);
        if (r.calibrationOk)
            assert(Car_SetOdometry((int)lround(1000*r.calibration.distanceScale),
                   (int)lround(1000*r.calibration.turnScale),(int)lround(1000*r.calibration.bias)));
    }
    if (mode && manualPrior[0]) assert(Car_SetOdometry(manualPrior[0],manualPrior[1],manualPrior[2]));
    assert(Car_SetPace(pace));
    Car_SimTick(); Car_Start();
    unsigned still = 0;
    r.outcome = "timeout";
    for (unsigned i=0; i<160u*CAR_CONTROL_HZ; ++i)
    {
        double c = cos(heading), s = sin(heading);
        LineMask=raceSample(field,x,y,heading,lead,pitch,width);
        if (mode == 3 && i == 6u*CAR_CONTROL_HZ) Device = 0;
        Mpu6050_Service(Car_GetTick(),0u);
        uint16_t previousDuty[2]={Duty[0],Duty[1]};
        Car_SimTick();
        CarStatus_t state;
        Car_GetStatus(&state);
        r.gyroTicks += state.GyroUsed;
        r.stage = state.RouteStage;
        HCourse_JudgeTask(&r.judge,x,y,heading,width,state.RouteSignals,task);
        if (trace) TraceH(trace,i,&state,&r,&body,x,y,previousDuty);
        r.seconds = i*DT; r.x = x; r.y = y; r.stopMm=1000*hypot(x-(task==1 ? 1 : 0),y);
        if (state.Mode != CAR_TRACKING && state.Mode != CAR_ROUTE_FINISHED)
        { r.outcome = state.Mode == CAR_FAULT ? "wheel_fault" : "lost"; break; }
        if (state.Mode == CAR_ROUTE_FINISHED && hypot(body.vx,body.vy) < .012 && fabs(body.yawRate) < .08)
        {
            if (++still >= CAR_CONTROL_HZ/5u)
            {
                if (r.judge.gates != HCourse_Gates(task)) r.outcome = "missed_gate";
                else if (r.judge.offPaint) r.outcome = "off_arc";
                else if (r.judge.signals != HCourse_Gates(task)+1 || r.judge.signalMiss > 0) r.outcome = "signal_position";
                else if (HCourse_PointMiss(x,y,c,s,task==1 ? 2u : 0u)>0) r.outcome = "stop_position";
                else r.outcome = "finish";
                break;
            }
        }
        else still = 0;
        double surface[3] = {1,1,1};
        for (int w=0; w<3; ++w)
        {
            double lateral = w==2 ? 0 : (w==0 ? -.5 : .5)*track;
            double forward=0;
            if (w==2) Chassis_CasterContact(&p,&body,&forward,&lateral);
            double wx = x+c*forward-s*lateral, wy = y+s*forward+c*lateral;
            if (wx>1.435 && wy>.30 && wy<.53) surface[w]=p.patchFactor;
            if (field) surface[w]*=Field_Surface(field,wx,wy,p.patchFactor);
        }
        double voltage=1.0-.08*fmin(1,i*DT/45);
        if (field) voltage=Field_Voltage(field,&p,&body,Duty,voltage,DT);
        for (int sub=0; sub<PHYSICS_STEPS; ++sub)
        {
            ChassisContact contact;
            int supported=Chassis_Step(&p,&body,Duty,surface,voltage,DT/PHYSICS_STEPS,&contact);
            double smallest=fmin(contact.normal[0],fmin(contact.normal[1],contact.normal[2]));
            r.minSupport=fmin(r.minSupport,smallest/(p.mass*CHASSIS_G));
            if (!supported) { r.outcome="support_lost"; return r; }
            ++r.physicsSteps;
            if (contact.gripLimited) ++r.gripSteps;
            double speed=hypot(body.vx,body.vy);
            r.maxSpeed=fmax(r.maxSpeed,speed);
            r.distance+=speed*(DT/PHYSICS_STEPS);
        }
        for (int w=0; w<2; ++w) Ticks[w] = body.wheelAngle[w]*CountsPerRev((Wheel_t)w)/(2*PI);
        if (field) Field_Encoders(field,Ticks);
        Chassis_Axle(&p,&body,&x,&y);
        heading = body.heading;
        YawDps=field ? Field_Gyro(field,body.yawRate*180/PI,i,DT) : body.yawRate*180/PI+.65*sin(i*.42);
    }
    return r;
}

static int CompareSeconds(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x>y)-(x<y);
}

static void TestRaceNavigation(void)
{
    CarStatus_t state;
    HNav nav;
    HJudge judge = {0};
    HJudge straight={0}, wrong={0}, oval={0};
    HCourse_JudgeTask(&straight,0,0,0,.018,1,1);
    HCourse_JudgeTask(&straight,1,0,0,.018,2,1);
    assert(straight.gates==1 && straight.signals==2 && straight.signalMiss==0);
    HCourse_JudgeTask(&wrong,1,.8,0,.018,0,2);
    assert(wrong.gates==0); /* C must not stand in for B. */
    HCourse_JudgeTask(&oval,0,0,0,.018,1,2);
    HCourse_JudgeTask(&oval,1,0,0,.018,2,2);
    for (unsigned k=0;k<=160;++k) {
        double a=PI*k/160;
        HCourse_JudgeTask(&oval,1+.4*sin(a),.4*(1-cos(a)),a,.018,2,2);
    }
    HCourse_JudgeTask(&oval,1,.8,PI,.018,3,2);
    HCourse_JudgeTask(&oval,0,.8,PI,.018,4,2);
    for (unsigned k=0;k<=160;++k) {
        double a=PI*k/160;
        HCourse_JudgeTask(&oval,-.4*sin(a),.4*(1+cos(a)),PI+a,.018,4,2);
    }
    HCourse_JudgeTask(&oval,0,0,2*PI,.018,5,2);
    assert(oval.gates==4 && oval.signals==5 && !oval.offPaint && oval.signalMiss==0);
    assert(HCourse_Optical(.5,.4,0,0,.012,.018) == 0); /* White diagonal intersection. */
    assert(HCourse_Optical(1.4,.4,PI/2,0,.012,.018) != 0);
    HCourse_Judge(&judge,.5,.4,0,.018,1,4);
    assert(judge.signalMiss > .3 && judge.gates == 0);

    HNav_Start(&nav,0);
    for (unsigned i=0; i<100; ++i) HNav_Predict(&nav,3.0f,0,0,0,1.0f);
    assert(fabsf(nav.state[HNAV_X]-.3f) < .0001f && fabsf(nav.state[HNAV_Y]) < .0001f);
    nav.state[HNAV_HEADING] = -(float)PI;
    nav.state[HNAV_X] = .993f+nav.state[HNAV_LEAD]-.004f;
    HNav_Exit(&nav,0,4);
    assert(fabsf(nav.state[HNAV_X]-(.011f-.001f*CAR_SENSOR_LEAD_MM))<.004f &&
           fabsf(nav.state[HNAV_HEADING])<.01f);
    for (unsigned i=0; i<HNAV_N; ++i)
    {
        assert(nav.cov[i][i]>0.0f);
        for (unsigned j=0; j<HNAV_N; ++j)
            assert(isfinite(nav.cov[i][j]) && fabsf(nav.cov[i][j]-nav.cov[j][i])<1e-6f);
    }

    Car_Init(); Mpu6050_Enable(0,0); LineMask=0;
    for (unsigned i=0; i<32; ++i) Car_SimTick();
    Car_Start(); Car_GetStatus(&state); assert(state.Mode==CAR_LINE_LOST);
    assert(!Car_SelectCourse((HTask_t)5) && !Car_SelectCourse((HTask_t)-1));
    assert(Car_SelectCourse(H_TASK1));
    Car_GetStatus(&state); assert(state.Course==H_TASK1 && state.RouteLaps==0);
    assert(Car_SelectCourse(H_TASK2));
    Car_GetStatus(&state); assert(state.Course==H_TASK2 && state.RouteLaps==1);
    int prior[3];
    assert(HNav_ParsePrior("1008 993 -30",prior) && prior[0]==1008 && prior[2]==-30);
    assert(!HNav_ParsePrior("1008 993 -",prior) && !HNav_ParsePrior("1008 993 0 extra",prior));
    assert(!HNav_ParsePrior("1008000 993 -30",prior) && !HNav_ParsePrior("1008 993 255",prior));
    assert(!Car_SetOdometry(0,1000,0) && Car_SetOdometry(1008,993,-30));
    assert(Car_SetRoute(4) && !Car_SetRoute(3)); Car_SimTick(); Car_Start();
    Car_GetStatus(&state);
    assert(state.Mode==CAR_TRACKING && state.RouteSignals==1 && !Car_SetRoute(0));
    assert(Car_SimRace()->Nav.calibrated && !Car_SetOdometry(0,0,0));
    assert(fabsf(Car_SimRace()->Nav.state[HNAV_WHEEL_BIAS]+.030f)<1e-6f);
    GrayFrameAvailable=0;
    for (unsigned i=0; i<CAR_GRAY_TIMEOUT_TICKS; ++i) Car_SimTick();
    Car_GetStatus(&state);
    assert(state.Mode==CAR_GRAY_TIMEOUT && !Duty[0] && !Duty[1]);
    uint32_t elapsed=state.RouteElapsedTicks;
    Car_SimTick(); Car_GetStatus(&state); assert(state.RouteElapsedTicks==elapsed && elapsed>0);
    GrayFrameAvailable=1;
    assert(Car_SetOdometry(0,0,0));
    assert(Car_SetRoute(1)); Car_SimTick(); Car_Start();
    for (unsigned i=0; i<1800; ++i)
    {
        Ticks[0]+=17; Ticks[1]+=17; Car_SimTick();
        Car_GetStatus(&state);
        if (state.Mode!=CAR_TRACKING) break;
    }
    assert(state.Mode==CAR_ROUTE_LOST && !Duty[0] && !Duty[1]);
    assert(Car_SetRoute(0)); Car_SimTick(); Car_Start();
    Car_GetStatus(&state); assert(state.Mode==CAR_LINE_LOST);
}

static void ReportHCourse(unsigned task, int first, int trials, uint8_t pace, int detail,
                          const Overrides *vehicle, int feedback, FILE *trace,FILE *practiceLog)
{
    if (trace) fputs("time_s,x_m,y_m,heading_rad,estimated_x_m,estimated_y_m,estimated_heading_rad,half,stage,gates,"
                     "signals,gray_mask,visible,gyro_used,distance_scale,turn_scale,sensor_lead_m,wheel_bias_rad_m,"
                     "left_rpm,right_rpm,left_target_rpm,right_target_rpm,left_pwm,right_pwm,speed_m_s,"
                     "accel_long_m_s2,accel_lateral_m_s2,min_support_weight_fraction,"
                     "line_position,yaw_dps,previous_left_pwm,previous_right_pwm\n",trace);
    double *times = malloc((size_t)trials*sizeof(*times));
    assert(times);
    printf("route,mode,finished,trials,median_finish_s,p90_finish_s,under35_and_finished,max_finish_axle_offset_mm,min_finish_s,at_or_under24_and_finished,at_or_under40_h3");
    if (task<=2) printf(",required_s,at_or_under_required");
    putchar('\n');
    for (int m=0; m<4; ++m)
    {
        if (feedback>=0 && feedback!=m) continue;
        int passed=0, under=0, under24=0, under40=0,required=0;
        int timeLimit=task==1u ? 15 : 30;
        double worst=0;
        for (int k=0; k<trials; ++k)
        {
            unsigned id=plantSeed((unsigned)(first+k));
            HResult r=RunHCourse(id,task,m,pace,vehicle,trace,
                                 m==(feedback>=1 ? feedback : 1) ? practiceLog : NULL);
            if (detail) {
                fprintf(stderr,"H%u,%s,seed=%d,%s,s=%.2f,gates=%u,signals=%u,signal_miss_mm=%.1f,off_arc=%d,"
                "x=%.3f,y=%.3f,gyro_ticks=%u,stage=%u,mass_kg=%.4f,cg_x_mm=%.2f,cg_y_mm=%.2f,cg_h_mm=%.2f,"
                "caster_x_mm=%.2f,mu=%.4f,patch_factor=%.4f,distance_m=%.3f,max_speed_m_s=%.3f,"
                "min_support_weight_fraction=%.4f,grip_steps=%u,physics_steps=%u",
                task,HFeedback[m],first+k,r.outcome,r.seconds,r.judge.gates,r.judge.signals,
                1000*r.judge.signalMiss,r.judge.offPaint,r.x,r.y,r.gyroTicks,(unsigned)r.stage,
                r.chassis.mass,1000*r.chassis.cgX,1000*r.chassis.cgY,1000*r.chassis.cgHeight,1000*r.chassis.casterX,
                r.chassis.grip,r.chassis.patchFactor,r.distance,r.maxSpeed,r.minSupport,r.gripSteps,r.physicsSteps);
                if (fieldEnabled) Field_Report(stderr,&r.field,&r.chassis);
                reportPlant(stderr,&r.chassis,id);
                double lengthMm,widthMm;
                HCourse_OutlineSize(&lengthMm,&widthMm);
                fprintf(stderr,",outline_length_mm=%.2f,outline_width_mm=%.2f",lengthMm,widthMm);
                fprintf(stderr,",chord_peak_mm=%.2f,chord_rms_mm=%.2f,arc_between_samples=%u",
                        1000*r.judge.chordPeak,
                        1000*sqrt(r.judge.chordSumSquared/fmax(1,r.judge.chordSamples)),r.judge.betweenArcSamples);
                if (m && practiceCalibration) fprintf(stderr,",calibrated=%d,cal_d=%.5f,cal_w=%.5f,cal_b_rad_m=%.5f,"
                    "cal_consistent=%u,cal_rms_mm=%.3f,cal_rms_deg=%.3f",r.calibrationOk,r.calibration.distanceScale,
                    r.calibration.turnScale,r.calibration.bias,r.calibration.consistent,1000*r.calibration.rmsDistance,
                    r.calibration.rmsYaw*180/PI);
                fputc('\n',stderr);
            }
            if (strcmp(r.outcome,"finish")==0)
            {
                times[passed++]=r.seconds; under+=r.seconds<=35; under24+=r.seconds<=24;
                required+=r.seconds<=timeLimit;
                under40+=r.seconds<=40; worst=fmax(worst,r.stopMm);
            }
        }
        printf("H%u,%s,%d,%d,",task,HFeedback[m],passed,trials);
        if (passed)
        {
            qsort(times,(size_t)passed,sizeof(*times),CompareSeconds);
            printf("%.2f,%.2f,",(times[(passed-1)/2]+times[passed/2])*.5,times[(9*passed+9)/10-1]);
        }
        else printf("NA,NA,");
        if (task==4) printf("%d,",under); else printf("NA,");
        if (passed) printf("%.1f,%.2f,",worst,times[0]); else printf("NA,NA,");
        if (task==4) printf("%d,NA\n",under24);
        else if (task==3) printf("NA,%d\n",under40);
        else printf("NA,NA,%d,%d\n",timeLimit,required);
    }
    free(times);
}

int main(int argc, char **argv)
{
#ifdef LINECAR_BENCH_PREVIOUS
    const char *const modes[] = {"classic", "previous_stable", "previous_stable_gyro"};
    const int firstMode = 1;
#else
    const char *const modes[] = {"classic", "stable", "stable_gyro"};
    const int firstMode = 0;
#endif
    int detail = 0, pace = 100, firstSeed = 90, trials = 8, dynamics = 1, hasOverride = 0, task = 0;
    const char *traceName=NULL, *practiceName=NULL, *outline=NULL;
    const char *courseName=NULL, *printedFile=NULL;
    int selectedCourse=-1, printOptions=0;
    double printScale=1.0, spotDiameter=3.0, coverage=.30;
    int feedback=-1;
    Overrides vehicle = {NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN,NAN};
    const struct { const char *name; double *field; double min, max; } fields[] = {
        {"--mass-kg", &vehicle.massKg, .1, 5}, {"--cg-x-mm", &vehicle.cgXmm, -300, 300},
        {"--cg-y-mm", &vehicle.cgYmm, -100, 100}, {"--cg-height-mm", &vehicle.heightMm, 0, 250},
        {"--caster-x-mm", &vehicle.casterXmm, -300, 300}, {"--grip", &vehicle.grip, 0, 2},
        {"--track-mm",&vehicle.trackMm,40,300},{"--diameter-mm",&vehicle.diameterMm,15,180},
        {"--motor-left-rpm",&vehicle.motorLeftRpm,30,1500},{"--motor-right-rpm",&vehicle.motorRightRpm,30,1500},
        {"--stall-nm",&vehicle.stallNm,.01,4},{"--caster-y-mm",&vehicle.casterYmm,-100,100},
        {"--lead-mm",&vehicle.leadMm,10,250},{"--pitch-mm",&vehicle.pitchMm,2,35}
    };
    Totals overall[3] = {{0}};
    for (int i = 1; i < argc; ++i)
    {
        if (strcmp(argv[i], "--detail") == 0) detail = 1;
        else if (!strcmp(argv[i],"--replicate") && i+1<argc)
        { if (!ReadNumber(argv[++i],0,1000000,&replicate)) return 2; }
        else if (!strcmp(argv[i],"--caster") && i+1<argc) {
            const char *type=argv[++i];
            if (!strcmp(type,"ball")) casterModel=1;
            else if (!strcmp(type,"swivel")) casterModel=2;
            else if (!strcmp(type,"auto")) casterModel=0;
            else return 2;
        }
        else if (!strcmp(argv[i],"--outline") && i+1<argc) outline=argv[++i];
        else if (!strcmp(argv[i],"--population") && i+1<argc) {
            const char *population=argv[++i];
            if (!strcmp(population,"mixed")) mixedPopulation=1;
            else if (!strcmp(population,"legacy")) mixedPopulation=0;
            else return 2;
        }
        else if (!strcmp(argv[i],"--bench-calibration")) practiceCalibration=1;
        else if (!strcmp(argv[i],"--calibration-log") && i+1<argc) practiceName=argv[++i];
        else if (!strcmp(argv[i],"--odom") && i+1<argc) {
            if (!HNav_ParsePrior(argv[++i],manualPrior)) return 2;
        }
        else if (!strcmp(argv[i],"--environment") && i+1<argc) {
            ++i;
            if (!strcmp(argv[i],"field")) fieldEnabled=1;
            else if (!strcmp(argv[i],"reference")) fieldEnabled=0;
            else return 2;
        }
        else if (strcmp(argv[i],"--course")==0 && i+1<argc) courseName=argv[++i];
        else if (strcmp(argv[i],"--printed")==0 && i+1<argc) printedFile=argv[++i];
        else if ((!strcmp(argv[i],"--print-scale") || !strcmp(argv[i],"--spot-mm") ||
                  !strcmp(argv[i],"--coverage")) && i+1<argc)
        {
            const char *key=argv[i++];
            char *end;
            double value=strtod(argv[i],&end);
            if (end==argv[i] || *end || !isfinite(value)) return 2;
            if (!strcmp(key,"--print-scale")) printScale=value;
            else if (!strcmp(key,"--spot-mm")) spotDiameter=value;
            else coverage=value;
            printOptions=1;
        }
        else if (strcmp(argv[i],"--trace")==0 && i+1<argc) traceName=argv[++i];
        else if (strcmp(argv[i],"--feedback")==0 && i+1<argc)
        {
            ++i;
            for (feedback=0; feedback<4 && strcmp(argv[i],HFeedback[feedback]); ++feedback) {}
            if (feedback==4) return 2;
        }
        else if (strcmp(argv[i], "--route") == 0 && i+1 < argc)
        {
            ++i;
            if (argv[i][0]=='h' && argv[i][1]>='1' && argv[i][1]<='4' && !argv[i][2])
                task=argv[i][1]-'0';
            else if (strcmp(argv[i],"line")!=0) return 2;
        }
        else if (strcmp(argv[i], "--pace") == 0 && i + 1 < argc)
        { if (!ReadNumber(argv[++i], 40, 100, &pace)) return 2; }
        else if (strcmp(argv[i], "--first-seed") == 0 && i + 1 < argc)
        { if (!ReadNumber(argv[++i], 0, 1000000, &firstSeed)) return 2; }
        else if (strcmp(argv[i], "--trials") == 0 && i + 1 < argc)
        { if (!ReadNumber(argv[++i], 1, 10000, &trials)) return 2; }
        else if (strcmp(argv[i], "--model") == 0 && i + 1 < argc)
        {
            ++i;
            if (strcmp(argv[i], "dynamics") == 0) dynamics = 1;
            else if (strcmp(argv[i], "kinematic") == 0) dynamics = 0;
            else return 2;
        }
        else
        {
            size_t j = 0;
            while (j < sizeof(fields)/sizeof(fields[0]) && strcmp(argv[i], fields[j].name)) ++j;
            if (j == sizeof(fields)/sizeof(fields[0]) || ++i == argc) return 2;
            char *end;
            double value = strtod(argv[i], &end);
            if (end == argv[i] || *end || !isfinite(value) || value < fields[j].min ||
                value > fields[j].max) return 2;
            *fields[j].field = value;
            hasOverride = 1;
        }
    }
    if (fieldEnabled && !dynamics) { fputs("Field requires dynamics.\n",stderr); return 2; }
    if (!dynamics && (hasOverride || casterModel)) { fputs("Vehicle parameters require the dynamics model.\n", stderr); return 2; }
    if (task && !dynamics) return 2;
    if ((!task && (practiceCalibration || manualPrior[0] || outline)) ||
        (practiceCalibration && manualPrior[0]) || (practiceName && !practiceCalibration)) return 2;
    if (printedFile) selectedCourse=PRINTED;
    else if (courseName)
    {
        for (selectedCourse=0;selectedCourse<COURSE_COUNT && strcmp(Names[selectedCourse],courseName);++selectedCourse) {}
        if (selectedCourse==COURSE_COUNT) return 2;
    }
    if ((selectedCourse>=0 && task) || (printOptions && !printedFile) || printScale<.5 || printScale>4 ||
        coverage<=0 || coverage>1 || spotDiameter<0 || spotDiameter>10) return 2;
    if ((!task && feedback==3) || (traceName && (trials!=1 || feedback<1 || (!task && selectedCourse<0))))
    { fputs("Trace requires one course, one vehicle and one feedback mode.\n",stderr); return 2; }
    if (fabs(vehicle.casterXmm) < 1) { fputs("Caster must be separated from the drive axle.\n", stderr); return 2; }
    TestChassis();
    OdomLab_Test();
    HCourse_TestOutline();
    TestImu();
    TestTracking();
    TestRaceNavigation();
#ifndef LINECAR_BENCH_PREVIOUS
    TestArcTracking();
    TestDifficultTurns();
#endif
    if (task)
    {
        if (outline && !HCourse_LoadOutline(outline)) { fputs("Invalid outline CSV.\n",stderr); return 2; }
        FILE *trace=traceName ? fopen(traceName,"w") : NULL;
        if (traceName && !trace) { perror("Cannot open trace"); return 2; }
        FILE *lab=practiceName ? fopen(practiceName,"w") : NULL;
        if (practiceName && !lab) { perror("Cannot open calibration log"); if (trace) fclose(trace); return 2; }
        if (lab) fputs("vehicle,run,left_ticks,right_ticks,arc_mm,yaw_deg\n",lab);
        ReportHCourse((unsigned)task,firstSeed,trials,(uint8_t)pace,detail,&vehicle,feedback,trace,lab);
        if (lab) { int failed=ferror(lab); if (fclose(lab) || failed) return 2; }
        if (trace) { int failed=ferror(trace); if (fclose(trace) || failed) return 2; }
        return 0;
    }
    if (printedFile)
    {
        if (!Printed_Load(&Printed,printedFile,printScale,spotDiameter,coverage,STEP,Path,
                          sizeof(Path)/sizeof(*Path),&PathSize,&Finish)) return 2;
        SlickCount=0;
    }
    if (traceName)
    {
        lineTrace=fopen(traceName,"w");
        if (!lineTrace) { perror("Cannot open trace"); Printed_Free(&Printed); return 2; }
        fputs("time_s,x_m,y_m,heading_rad,ref_index,progress,ref_x_m,ref_y_m,gray_mask,visible,ambiguous,"
              "position,left_rpm,right_rpm,left_target_rpm,right_target_rpm,left_pwm,right_pwm,mode\n",lineTrace);
    }
    printf("course,mode,finished,trials,mean_finish_s,finish_axle_rms_mm,finish_axle_peak_mm,finish_distance_rms_mm");
    if (dynamics) printf(",line_lost,support_lost,timeout,controller_stop,grip_limited_pct");
    if (printedFile) printf(",off_course");
    putchar('\n');
    int firstCourse=selectedCourse<0 ? 0 : selectedCourse;
    int lastCourse=selectedCourse<0 ? COURSE_COUNT-1 : selectedCourse;
    for (int course=firstCourse; course<=lastCourse; ++course)
    {
        const char *label=course==PRINTED ? (courseName?courseName:"printed") : Names[course];
        if (course!=PRINTED) {
            MakeCourse((Course)course);
            if (fieldEnabled) Floor_Build(Path,PathSize,STEP,course==NOISE || course==MIXED);
        }
        for (int mode = firstMode; mode < 3; ++mode)
        {
            if (feedback>=0 && feedback!=mode) continue;
            Totals track = {0};
            for (int seed = 0; seed < trials; ++seed)
            {
                unsigned runSeed = (unsigned)(firstSeed + seed);
                unsigned id=plantSeed(runSeed);
                Result r = Run((Course)course, id, mode, (uint8_t)pace, dynamics ? &vehicle : NULL);
                if (detail)
                {
                    fprintf(stderr,"%s,%s,seed=%u,finish=%d,s=%.2f,progress=%.3f,distance_rms_mm=%.3f,peak_mm=%.3f",
                            label,modes[mode],runSeed,r.finished,r.seconds,r.progress,
                            r.forwardSteps ? 1000*sqrt(r.pathSum2/r.forwardSteps) : 0.0,1000*sqrt(r.peak));
                    if (dynamics)
                        fprintf(stderr,",reason=%s,mass_kg=%.4f,cg_x_mm=%.2f,cg_y_mm=%.2f,cg_h_mm=%.2f,"
                                "caster_x_mm=%.2f,mu=%.4f,patch_factor=%.4f,limited_steps=%d,physics_steps=%d",
                                Reasons[r.reason],r.chassis.mass,1000*r.chassis.cgX,1000*r.chassis.cgY,
                                1000*r.chassis.cgHeight,1000*r.chassis.casterX,r.chassis.grip,
                                r.chassis.patchFactor,r.limitedSteps,r.physicsSteps);
                    if (fieldEnabled) Field_Report(stderr,&r.field,&r.chassis);
                    if (dynamics) reportPlant(stderr,&r.chassis,id);
                    fputc('\n',stderr);
                }
                IncludeRun(&track, &r);
                IncludeRun(&overall[mode], &r);
            }
            Report(label, modes[mode], &track, trials, dynamics);
        }
    }
    for (int mode = firstMode; mode < 3; ++mode)
        if (feedback<0 || feedback==mode)
            Report("all", modes[mode], &overall[mode], trials*(lastCourse-firstCourse+1), dynamics);
    Printed_Free(&Printed);
    if (lineTrace) { int failed=ferror(lineTrace); if (fclose(lineTrace) || failed) return 2; }
    return 0;
}
