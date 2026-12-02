#include "odometry_fit.h"
#include <math.h>
#include <string.h>

static void accumulate(double a[3][4],const double h[3],double y,double w)
{
    for (unsigned i=0;i<3;++i) {
        for (unsigned j=0;j<3;++j) a[i][j]+=w*h[i]*h[j];
        a[i][3]+=w*h[i]*y;
    }
}

/* Three unknowns: left and right wheel gains and track / nominal track. */
static int solve(double a[3][4],double x[3])
{
    double largest=fmax(a[0][0],fmax(a[1][1],a[2][2]));
    if (largest<=0) return 0;
    for (unsigned i=0;i<3;++i) {
        unsigned pivot=i;
        for (unsigned j=i+1;j<3;++j)
            if (fabs(a[j][i])>fabs(a[pivot][i])) pivot=j;
        if (fabs(a[pivot][i])<largest*1e-8) return 0;
        for (unsigned j=i;j<4;++j) {
            double tmp=a[i][j]; a[i][j]=a[pivot][j]; a[pivot][j]=tmp;
        }
        for (unsigned j=i+1;j<3;++j) {
            double mult=a[j][i]/a[i][i];
            for (unsigned k=i;k<4;++k) a[j][k]-=mult*a[i][k];
        }
    }
    for (int i=2;i>=0;--i) {
        double v=a[i][3];
        for (int j=i+1;j<3;++j) v-=a[i][j]*x[j];
        x[i]=v/a[i][i];
    }
    return 1;
}

int Odom_Fit(const OdomMeasurement *rows,size_t count,double nominalTrack,OdomEstimate *fit)
{
    if (!rows || !fit || count<3 || !(nominalTrack>.05 && nominalTrack<.4)) return 0;
    double minYaw=0,maxYaw=0;
    for (size_t i=0;i<count;++i) {
        const OdomMeasurement *r=&rows[i];
        if (!isfinite(r->left) || !isfinite(r->right) || !isfinite(r->arc) ||
            !isfinite(r->yaw) || r->arc<.12 || r->left+r->right<=0) return 0;
        minYaw=fmin(minYaw,r->yaw); maxYaw=fmax(maxYaw,r->yaw);
    }
    if (minYaw>-.25 || maxYaw<.25) return 0;
    double x[3]={1,1,1};
    /* Each manoeuvre has a length and an angle observation. Huber weights
     * limit the influence of an incorrect endpoint or a single slipping run. */
    for (unsigned pass=0;pass<8;++pass) {
        double a[3][4]={{0}};
        for (size_t i=0;i<count;++i) {
            const OdomMeasurement *r=&rows[i];
            double distanceStd=.002+.003*r->arc, angleStd=.011+.007*fabs(r->yaw);
            double d[3]={.5*r->left,.5*r->right,0};
            double h[3]={r->left/nominalTrack,-r->right/nominalTrack,-r->yaw};
            double ed=(x[0]*d[0]+x[1]*d[1]-r->arc)/distanceStd;
            double ea=(x[0]*h[0]+x[1]*h[1]+x[2]*h[2])/angleStd;
            double w=pass ? fmin(1,1.8/fmax(1e-12,hypot(ed,ea))) : 1;
            accumulate(a,d,r->arc,w/(distanceStd*distanceStd));
            accumulate(a,h,0,w/(angleStd*angleStd));
        }
        if (!solve(a,x)) return 0;
    }
    memset(fit,0,sizeof(*fit));
    fit->track=nominalTrack*x[2];
    if (!(fit->track>.04 && fit->track<.45)) return 0;
    fit->distanceScale=.5*(x[0]+x[1]);
    fit->turnScale=fit->distanceScale/x[2];
    fit->bias=(x[0]-x[1])/fit->track;
    for (size_t i=0;i<count;++i) {
        const OdomMeasurement *r=&rows[i];
        double ed=.5*(x[0]*r->left+x[1]*r->right)-r->arc;
        double ea=(x[0]*r->left-x[1]*r->right)/fit->track-r->yaw;
        fit->rmsDistance+=ed*ed; fit->rmsYaw+=ea*ea;
        if (fabs(ed)<.012+.012*r->arc && fabs(ea)<.040+.025*fabs(r->yaw)) ++fit->consistent;
    }
    fit->rmsDistance=sqrt(fit->rmsDistance/count);
    fit->rmsYaw=sqrt(fit->rmsYaw/count);
    return fit->consistent>=3 && 3u*fit->consistent>=2u*count &&
           fit->distanceScale>=.870 && fit->distanceScale<=1.120 &&
           fit->turnScale>=.760 && fit->turnScale<=1.250 && fabs(fit->bias)<=.240;
}

#ifdef ODOM_FIT_CLI
#include <stdio.h>
#include <stdlib.h>
int main(void)
{
    double track;
    unsigned n;
    if (scanf("%lf%u",&track,&n)!=2 || n<3 || n>100000) return 2;
    OdomMeasurement *row=malloc(n*sizeof(*row));
    if (!row) return 2;
    for (unsigned i=0;i<n;++i)
        if (scanf("%lf%lf%lf%lf",&row[i].left,&row[i].right,&row[i].arc,&row[i].yaw)!=4) {
            free(row); return 2;
        }
    OdomEstimate fit;
    int ok=Odom_Fit(row,n,track,&fit);
    free(row);
    if (!ok) { fputs("Insufficient consistent distance and signed left/right turn measurements.\n",stderr); return 1; }
    printf("%.9g %.9g %.9g %.9g %.9g %.9g %u\n",fit.distanceScale,fit.turnScale,fit.bias,
           fit.track,fit.rmsDistance,fit.rmsYaw,fit.consistent);
    return 0;
}
#endif
