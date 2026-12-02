#include "odometry_lab.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>

#define LAB_PI 3.14159265358979323846

static double noise(uint32_t *state,double bound)
{
    *state=*state*1664525u+1013904223u;
    return bound*((double)(*state>>8)/8388608.0-1);
}

int OdomLab_Measure(const ChassisParams *vehicle,unsigned seed,double diameter,double nominalTrack,
                    const double countsPerRev[2],FILE *log,OdomEstimate *estimate)
{
    static const double demand[][2]={{85,85},{97,65},{65,97},{104,79},{79,104},{96,96}};
    enum {RUNS=sizeof(demand)/sizeof(demand[0])};
    const double road[3]={1,1,1};
    uint32_t instrument=seed*2246822519u+3266489917u;
    OdomMeasurement measurements[RUNS];
    for (unsigned run=0;run<RUNS;++run) {
        ChassisState body;
        Chassis_Init(vehicle,&body,0,0,0);
        double lastMarkX=noise(&instrument,.0007),lastMarkY=noise(&instrument,.0007);
        double firstHeading=noise(&instrument,.005),arc=0,integrator[2]={0};
        int previous[2]={0},counts[2]={0};
        for (unsigned tick=0;tick<270;++tick) {
            uint16_t duty[2];
            for (unsigned w=0;w<2;++w) {
                double target=demand[run][w]*fmin(1,(tick+1)/32.0);
                double rpm=(counts[w]-previous[w])*6000.0/countsPerRev[w];
                double err=target-rpm;
                integrator[w]=fmin(150,fmax(-100,integrator[w]+err*.048));
                duty[w]=tick<230 ? (uint16_t)fmin(660,fmax(0,25+3.9*target+1.5*err+integrator[w])) : 0;
                previous[w]=counts[w];
            }
            for (unsigned sub=0;sub<10;++sub) {
                ChassisContact contact;
                if (!Chassis_Step(vehicle,&body,duty,road,.965,.001,&contact)) return 0;
            }
            for (unsigned w=0;w<2;++w)
                counts[w]=(int)lround(body.wheelAngle[w]*countsPerRev[w]/(2*LAB_PI));
            /* An external practice measurement resolves the axle midpoint at
             * 50-ms intervals. Neither this channel nor any body parameter
             * is available to the estimator or to the timed controller. */
            if ((tick+1)%5u==0) {
                double x,y;
                Chassis_Axle(vehicle,&body,&x,&y);
                x+=noise(&instrument,.0007); y+=noise(&instrument,.0007);
                arc+=hypot(x-lastMarkX,y-lastMarkY);
                lastMarkX=x; lastMarkY=y;
            }
        }
        double yaw=body.heading+noise(&instrument,.005)-firstHeading;
        double observedArc=arc+noise(&instrument,.002);
        measurements[run]=(OdomMeasurement){counts[0]*LAB_PI*diameter/countsPerRev[0],
                          counts[1]*LAB_PI*diameter/countsPerRev[1],observedArc,yaw};
        if (log) fprintf(log,"%u,%u,%d,%d,%.5f,%.5f\n",seed,run+1,counts[0],counts[1],
                         observedArc*1000,yaw*180/LAB_PI);
    }
    return Odom_Fit(measurements,RUNS,nominalTrack,estimate);
}

void OdomLab_Test(void)
{
    const double kl=1.017,kr=.998,track=.142;
    const double angle[6]={0,1.45,-1.6,.94,-1.12,.1};
    OdomMeasurement m[6];
    OdomEstimate result;
    for (int i=0;i<6;++i) {
        double a=angle[i],d=.7+.03*i;
        m[i]=(OdomMeasurement){(d+.5*track*a)/kl,(d-.5*track*a)/kr,d,a};
    }
    assert(Odom_Fit(m,6,.145,&result));
    assert(fabs(result.track-track)<1e-9 && fabs(result.bias-(kl-kr)/track)<1e-8);
    assert(fabs(result.distanceScale-.5*(kl+kr))<1e-9 && result.consistent==6);
    m[0].arc+=.1;
    assert(Odom_Fit(m,6,.145,&result) && result.consistent==5 && fabs(result.track-track)<.003);
    m[0].yaw=NAN; assert(!Odom_Fit(m,6,.145,&result));
    for (int i=0;i<6;++i) m[i].yaw=0;
    assert(!Odom_Fit(m,6,.145,&result));
}
