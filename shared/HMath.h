#ifndef LINECAR_H_MATH_H
#define LINECAR_H_MATH_H

#include <math.h>

#define HM_PI 3.14159265358979323846f
#define HM_HALF_PI 1.57079632679489661923f
#define HM_TAU 6.28318530717958647692f

/* The course frame normally stays within a single turn of zero. */
static inline float HMath_Wrap(float x)
{
    if (x > 3*HM_PI || x < -3*HM_PI) x=fmodf(x, HM_TAU);
    if (x > HM_PI) x-=HM_TAU;
    if (x < -HM_PI) x+=HM_TAU;
    return x;
}

/* Reduce to +/- pi/4. The remainders of the odd degree-7 and even
 * degree-8 series in that interval are below 3.2e-7 and 2.6e-8. */
static inline void HMath_SinCos(float a,float *s,float *c)
{
    a=HMath_Wrap(a);
    int quadrant=(int)(a*(2.0f/HM_PI)+(a>=0 ? .5f : -.5f));
    float u=a-quadrant*HM_HALF_PI,z=u*u;
    float sn=u*(1+z*(-1.0f/6+z*(1.0f/120-z/5040)));
    float cs=1+z*(-1.0f/2+z*(1.0f/24+z*(-1.0f/720+z/40320)));
    switch ((unsigned)quadrant & 3u) {
        case 0: *s=sn; *c=cs; break;
        case 1: *s=cs; *c=-sn; break;
        case 2: *s=-sn; *c=-cs; break;
        default: *s=-cs; *c=sn; break;
    }
}

/* Odd minimax polynomial on [0,1], then reconstruct the quadrant.
 * Course geometry handles a coincident pair of points as an angle of zero. */
static inline float HMath_Atan2(float y,float x)
{
    float ax=fabsf(x),ay=fabsf(y);
    if (ax==0 && ay==0) return 0;
    int steep=ay>ax;
    float ratio=steep ? ax/ay : ay/ax, square=ratio*ratio;
    float angle=ratio*(0.9998663641f + square*(-0.3303047853f + square*(0.1801587703f + square*(-0.0851552905f + square*(0.0208445387f)))));
    if (steep) angle=HM_HALF_PI-angle;
    if (x<0) angle=HM_PI-angle;
    return y<0 ? -angle : angle;
}
#endif
