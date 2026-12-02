#include "field.h"
#include <math.h>

uint32_t Field_MixSeed(uint32_t value)
{
    value^=value>>16; value*=0x7feb352du;
    value^=value>>15; value*=0x846ca68bu;
    return value^(value>>16);
}

static double sample(uint32_t *rng,double low,double high)
{
    *rng=*rng*1664525u+1013904223u;
    return low+(high-low)*((*rng>>8)/16777216.0);
}

void Field_Init(Field *f,ChassisParams *p,unsigned seed)
{
    *f=(Field){0};
    f->initialSupply=1;
    f->seed=Field_MixSeed(seed+0x91e10da5u);
    uint32_t rng=f->seed;
    p->radiusMismatch=sample(&rng,-.012,.012);
    p->casterTrail=sample(&rng,.008,.019);
    p->swivelInertia=sample(&rng,.000002,.000020);
    p->swivelDamping=sample(&rng,.00008,.00050);
    p->initialCasterAngle=sample(&rng,-.55,.55);
    f->barYaw=sample(&rng,-.035,.035);
    f->barShift=sample(&rng,-.002,.002);
    f->opticalDelay=(unsigned)sample(&rng,0,3);
    f->encoderDelay=(unsigned)sample(&rng,0,2);
    f->gyroGain=sample(&rng,.988,1.012);
    f->gyroDrift=sample(&rng,-.35,.35);
    f->vibration=sample(&rng,.15,1.1);
    f->resistance=sample(&rng,.04,.16);
    f->patchX=sample(&rng,.31,.73); f->patchY=sample(&rng,.18,.66);
    f->patchWidth=sample(&rng,.07,.19); f->patchHeight=sample(&rng,.035,.09);
    f->patchAngle=sample(&rng,-1.4,1.4);
}

void Field_NewSession(Field *f,ChassisParams *p,uint32_t seed)
{
    f->seed=Field_MixSeed(seed+0x9b436d19u);
    uint32_t rng=f->seed;
    double forkAngle=sample(&rng,-.55,.55);
    if (p->casterTrail>0) p->initialCasterAngle=forkAngle;
    f->initialSupply=sample(&rng,.93,1.02);
    f->gyroDrift=sample(&rng,-.35,.35);
    f->vibration=sample(&rng,.15,1.1);
    f->opticalDelay=(unsigned)sample(&rng,0,3);
    f->encoderDelay=(unsigned)sample(&rng,0,2);
    f->patchX=sample(&rng,.31,.73); f->patchY=sample(&rng,.18,.66);
    f->patchWidth=sample(&rng,.07,.19); f->patchHeight=sample(&rng,.035,.09);
    f->patchAngle=sample(&rng,-1.4,1.4);
}

void Field_Bar(const Field *f,double *x,double *y,double *angle,double lead)
{
    double c=cos(*angle),s=sin(*angle);
    *x+=c*lead-s*f->barShift; *y+=s*lead+c*f->barShift;
    *angle+=f->barYaw;
}

/* The noise at a given absolute tick is shared by every feedback mode. An
 * optical white frame is still a successfully delivered electrical frame. */
uint16_t Field_Optics(Field *f,uint16_t raw)
{
    uint32_t t=f->frame++, hit=Field_MixSeed(f->seed+0x9e3779b9u*t);
    uint32_t before=Field_MixSeed(f->seed+0x9e3779b9u*(t-1u));
    if (hit%1800u==0u || (t && before%3600u==0u)) raw=0;
    else if (hit%950u==1u) raw^=(uint16_t)(1u<<((hit>>12)%10u));
    if (!f->primed) {
        f->previousMask[0]=f->previousMask[1]=raw;
        f->primed=1;
    }
    uint16_t observed=f->opticalDelay ? f->previousMask[f->opticalDelay-1u] : raw;
    f->previousMask[1]=f->previousMask[0]; f->previousMask[0]=raw;
    return observed;
}

void Field_Encoders(Field *f,double counts[2])
{
    for (int i=0;i<2;++i) {
        double latest=counts[i];
        if (f->encoderDelay) counts[i]=f->previousCount[i];
        f->previousCount[i]=latest;
    }
}

double Field_Gyro(const Field *f,double rateDps,unsigned tick,double dt)
{
    double elapsed=tick*dt;
    return f->gyroGain*rateDps+f->gyroDrift*(elapsed/(elapsed+18.0))+
           f->vibration*sin(tick*.72+f->barYaw*20);
}

/* Battery Thevenin drop with a polarization time constant. The normalized
 * motor current uses command minus back EMF and counts only motoring current. */
double Field_Voltage(Field *f,const ChassisParams *p,const ChassisState *body,
                     const uint16_t duty[2],double openCircuit,double dt)
{
    openCircuit*=f->initialSupply;
    double current=0;
    for (int i=0;i<2;++i) {
        double fraction=fmax(0,((double)duty[i]-32)/968.0);
        current+=fmax(0,openCircuit*fraction-body->omega[i]/p->freeOmega[i]);
    }
    double equilibrium=.5*current*f->resistance;
    f->sag+=dt/(.060+dt)*(equilibrium-f->sag);
    return fmax(.65,openCircuit-f->sag);
}

double Field_Surface(const Field *f,double x,double y,double reduced)
{
    double dx=x-f->patchX,dy=y-f->patchY;
    if (fabs(dx)>.16 || fabs(dy)>.16) return 1;
    double c=cos(f->patchAngle),s=sin(f->patchAngle);
    return fabs(c*dx+s*dy)<=.5*f->patchWidth && fabs(-s*dx+c*dy)<=.5*f->patchHeight ? reduced : 1;
}

void Field_Report(FILE *out,const Field *f,const ChassisParams *p)
{
    fprintf(out,",environment=field,radius_delta_pct=%.3f,caster_trail_mm=%.2f,swivel_inertia_kg_m2=%.8f,"
                "swivel_damping_Nms=%.6f,caster_initial_deg=%.3f,bar_yaw_deg=%.3f,bar_shift_mm=%.3f,"
                "optical_delay_ticks=%u,encoder_delay_ticks=%u,gyro_scale=%.5f,gyro_drift_dps=%.3f,"
                "gyro_vibration_dps=%.3f,battery_resistance_fraction=%.4f,patch_x_m=%.3f,patch_y_m=%.3f,"
                "patch_width_m=%.3f,patch_height_m=%.3f,patch_angle_rad=%.3f,initial_supply_fraction=%.4f",
            100*p->radiusMismatch,1000*p->casterTrail,p->swivelInertia,p->swivelDamping,
            57.295779513*p->initialCasterAngle,57.295779513*f->barYaw,1000*f->barShift,
            f->opticalDelay,f->encoderDelay,f->gyroGain,f->gyroDrift,f->vibration,f->resistance,
            f->patchX,f->patchY,f->patchWidth,f->patchHeight,f->patchAngle,f->initialSupply);
}
