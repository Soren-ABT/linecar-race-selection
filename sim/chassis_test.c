#include "chassis.h"
#include <assert.h>
#include <math.h>

static ChassisParams Nominal(void)
{
    ChassisParams p = {
        .mass=1, .cgX=-.042, .cgY=0, .cgHeight=.05, .casterX=-.14, .track=.145,
        .radius=.0325, .yawInertia=.0064, .wheelInertia=.00010, .stallTorque=.24,
        .freeOmega={26,26}, .grip=.75, .driveRolling=.015, .casterRolling=.025, .patchFactor=.3
    };
    return p;
}

static void TestLoads(void)
{
    ChassisParams p = Nominal();
    double n[3], loaded[3];
    assert(Chassis_Loads(&p, 0, 0, n));
    assert(fabs(n[0] - .35*CHASSIS_G) < 1e-10 && fabs(n[1]-n[0]) < 1e-10);
    assert(fabs(n[2] - .30*CHASSIS_G) < 1e-10);
    assert(Chassis_Loads(&p, 2, 1, loaded));
    assert(loaded[2] > n[2] && loaded[0] > loaded[1]);
    assert(fabs(loaded[0]+loaded[1]+loaded[2]-p.mass*CHASSIS_G) < 1e-10);
    p.cgY = .010;
    assert(Chassis_Loads(&p, 0, 0, n) && n[1] > n[0]);
    assert(fabs((n[1]-n[0])*p.track*.5 - p.mass*CHASSIS_G*p.cgY) < 1e-10);
    p.casterX = .14; p.cgX = .042;
    assert(Chassis_Loads(&p, 0, 0, n) && Chassis_Loads(&p, 2, 0, loaded));
    assert(loaded[2] < n[2]);
    p.cgX = -.02;
    assert(!Chassis_Loads(&p, 0, 0, n));
    p.cgX = .042;
    assert(!Chassis_Loads(&p, 12, 0, n));
}

static ChassisState FixedCommand(const ChassisParams *p, const uint16_t duty[2], double dt, int steps)
{
    ChassisState s;
    ChassisContact contact;
    const double floor[3] = {1,1,1};
    Chassis_Init(p, &s, 0, 0, 0);
    for (int i = 0; i < steps; ++i) assert(Chassis_Step(p, &s, duty, floor, 1, dt, &contact));
    return s;
}

static void TestSwivel(void)
{
    ChassisParams p=Nominal();
    p.casterTrail=.014; p.swivelInertia=.000010; p.swivelDamping=.00022;
    const uint16_t straight[2]={360,360},turn[2]={400,230},mirrored[2]={230,400};
    ChassisState s=FixedCommand(&p,straight,.001,500);
    assert(fabs(s.heading)<1e-10 && fabs(s.casterRate)<1e-10 && s.vx>.15);
    p.initialCasterAngle=.45;
    s=FixedCommand(&p,straight,.001,1200);
    assert(fabs(s.casterHeading-s.heading)<.04);
    p.radiusMismatch=.010; p.cgY=.007;
    ChassisState left=FixedCommand(&p,turn,.001,500);
    ChassisState refined=FixedCommand(&p,turn,.0005,1000);
    assert(hypot(left.x-refined.x,left.y-refined.y)<.002 && fabs(left.heading-refined.heading)<.008);
    p.initialCasterAngle*=-1; p.radiusMismatch*=-1; p.cgY*=-1;
    ChassisState right=FixedCommand(&p,mirrored,.001,500);
    assert(fabs(left.x-right.x)<1e-9 && fabs(left.y+right.y)<1e-9);
    assert(fabs(left.heading+right.heading)<1e-9 && fabs(left.casterHeading+right.casterHeading)<1e-9);
    Chassis_Init(&p,&s,0,0,0);
    double cx,cy,normal[3]; Chassis_CasterContact(&p,&s,&cx,&cy);
    assert(Chassis_ContactLoads(&p,&s,normal));
    double weight=p.mass*CHASSIS_G;
    assert(fabs(normal[0]+normal[1]+normal[2]-weight)<1e-10);
    assert(fabs(normal[2]*cx-weight*p.cgX)<1e-10);
    assert(fabs((normal[1]-normal[0])*.5*p.track+normal[2]*cy-weight*p.cgY)<1e-10);
    p.casterY=.012;
    double offX,offY,newLoads[3];
    Chassis_CasterContact(&p,&s,&offX,&offY);
    assert(fabs(offX-cx)<1e-12 && fabs(offY-cy-.012)<1e-12);
    assert(Chassis_ContactLoads(&p,&s,newLoads));
    assert(fabs(newLoads[2]-normal[2])<1e-10 && newLoads[0]>normal[0]);
    p.casterY=0;
    p.cgY=0; p.radiusMismatch=.01; p.initialCasterAngle=0;
    s=FixedCommand(&p,straight,.001,700);
    assert(s.heading>.004);
    p.grip=0; p.initialCasterAngle=.5;
    s=FixedCommand(&p,straight,.001,500);
    assert(fabs(s.x-p.cgX)<1e-9 && fabs(s.casterHeading-.5)<1e-9);
    p.grip=.35;
    Chassis_Init(&p,&s,0,0,0);
    const double floor[3]={.8,1,.35};
    for (unsigned i=0;i<400;++i) {
        ChassisContact k;
        assert(Chassis_Step(&p,&s,turn,floor,1,.001,&k));
        for (int w=0;w<3;++w)
            assert(hypot(k.fx[w],k.fy[w])<=p.grip*floor[w]*k.normal[w]+1e-9);
    }
    p.casterX=0; p.casterTrail=0;
    assert(!Chassis_Loads(&p,0,0,normal));
}

void TestChassis(void)
{
    TestLoads();
    TestSwivel();
    ChassisParams p = Nominal();
    const uint16_t straight[2] = {360,360}, turn[2] = {400,230};
    ChassisState s = FixedCommand(&p, straight, .001, 400);
    assert(s.vx > .15 && fabs(s.vy) < 1e-10 && fabs(s.yawRate) < 1e-10);
    p.grip = 0;
    s = FixedCommand(&p, straight, .001, 400);
    assert(s.wheelAngle[0] > 1 && fabs(s.vx) < 1e-10 && fabs(s.x-p.cgX) < 1e-10);
    p = Nominal();
    ChassisState fine = FixedCommand(&p, turn, .0005, 1000);
    s = FixedCommand(&p, turn, .001, 500);
    assert(s.heading > 0 && hypot(s.x-fine.x, s.y-fine.y) < .001 && fabs(s.heading-fine.heading) < .005);

    p.grip = 1.5; p.mass = .7; p.yawInertia = .0064*p.mass;
    ChassisState light = FixedCommand(&p, straight, .001, 75);
    p.mass = 1.4; p.yawInertia = .0064*p.mass;
    ChassisState heavy = FixedCommand(&p, straight, .001, 75);
    assert(light.vx > heavy.vx*1.15);

    ChassisParams left = Nominal(), right;
    left.cgY = .009; left.grip = .42; right = left; right.cgY = -left.cgY;
    const uint16_t mirrored[2] = {turn[1],turn[0]};
    const double a[3] = {.30,1,1}, b[3] = {1,.30,1};
    ChassisState sl, sr;
    ChassisContact cl, cr;
    int limited = 0;
    Chassis_Init(&left, &sl, .1, .03, .12);
    Chassis_Init(&right, &sr, .1, -.03, -.12);
    double ax, ay;
    Chassis_Axle(&left, &sl, &ax, &ay);
    assert(fabs(ax-.1) < 1e-12 && fabs(ay-.03) < 1e-12);
    for (int i = 0; i < 500; ++i)
    {
        assert(Chassis_Step(&left,&sl,turn,a,1,.001,&cl));
        assert(Chassis_Step(&right,&sr,mirrored,b,1,.001,&cr));
        for (int wheel = 0; wheel < 2; ++wheel)
        {
            double cap = left.grip * a[wheel] * cl.normal[wheel];
            assert(hypot(cl.fx[wheel],cl.fy[wheel]) <= cap + 1e-10);
            if ((cl.gripLimited & (1u << wheel)) && fabs(cl.fx[wheel]) > .001 &&
                fabs(cl.fy[wheel]) > .001) ++limited;
        }
    }
    assert(limited && fabs(sl.x-sr.x) < 1e-9 && fabs(sl.y+sr.y) < 1e-9);
    assert(fabs(sl.heading+sr.heading) < 1e-9 && fabs(sl.wheelAngle[0]-sr.wheelAngle[1]) < 1e-9);
}
