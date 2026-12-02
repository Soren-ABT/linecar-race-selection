#include "HNav.h"
#include "CarConfig.h"
#include "HMath.h"
#include <math.h>
#include <string.h>

#define X HNAV_X
#define Y HNAV_Y
#define A HNAV_HEADING
#define D HNAV_DISTANCE_SCALE
#define W HNAV_TURN_SCALE
#define L HNAV_LEAD
#define B HNAV_WHEEL_BIAS
#define N HNAV_N
#define PI 3.14159265f

static float clamp(float v, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, v));
}

void HNav_Start(HNav *n, float heading)
{
    const float sigma[N] = {.007f,.007f,.034f,.038f,0.120f,.0085f,0.070f};
    memset(n, 0, sizeof(*n));
    n->state[A] = heading;
    n->state[D] = n->state[W] = 1.0f;
    n->state[L] = CAR_SENSOR_LEAD_MM*.001f;
    for (unsigned i=0; i<N; ++i) n->cov[i][i] = sigma[i]*sigma[i];
}

int HNav_ValidPrior(int distance,int turn,int bias)
{
    return distance>=870 && distance<=1120 && turn>=760 && turn<=1250 && bias>=-240 && bias<=240;
}

void HNav_UsePrior(HNav *n,int distance,int turn,int bias)
{
    if (!HNav_ValidPrior(distance,turn,bias)) return;
    n->state[D]=.001f*distance; n->state[W]=.001f*turn; n->state[B]=.001f*bias;
    n->cov[D][D]=.012f*.012f; n->cov[W][W]=.042f*.042f; n->cov[B][B]=.030f*.030f;
    n->calibrated=1;
}

int HNav_ParsePrior(const char *text,int values[3])
{
    for (unsigned k=0;k<3;++k) {
        while (*text==' ') ++text;
        int negative=*text=='-';
        if (negative || *text=='+') ++text;
        if (*text<'0' || *text>'9') return 0;
        int value=0;
        while (*text>='0' && *text<='9') {
            value=value*10+(*text++-'0');
            if (value>2000) return 0;
        }
        values[k]=negative ? -value : value;
        if (k<2 && *text!=' ') return 0;
    }
    while (*text==' ') ++text;
    return !*text && HNav_ValidPrior(values[0],values[1],values[2]);
}

/* Scalar observation update. A clipped innovation limits the effect of a
 * partially covered end cap or a single outer diode lit at a sharp entry. */
static void observe(HNav *n, const float h[N], float residual, float sd)
{
    float ph[N]={0},variance=sd*sd;
    for (unsigned j=0;j<N;++j) {
        if (h[j]==0) continue;
        for (unsigned i=0;i<N;++i) ph[i]+=n->cov[j][i]*h[j];
    }
    for (unsigned i=0;i<N;++i) if (h[i]!=0) variance+=ph[i]*h[i];
    if (variance <= 1e-12f) return;
    float limit=3*sqrtf(variance);
    float innovation=clamp(residual,-limit,limit);
    float inv=1/variance;
    for (unsigned i=0; i<N; ++i)
    {
        float gain=ph[i]*inv;
        n->state[i]+=gain*innovation;
        for (unsigned j=i; j<N; ++j)
        {
            float p=n->cov[i][j]-gain*ph[j];
            if (i==j) p=fmaxf(1e-12f,p);
            n->cov[i][j]=n->cov[j][i]=p;
        }
    }
    n->state[D]=clamp(n->state[D],.87f,1.12f);
    n->state[W]=clamp(n->state[W],.76f,1.25f);
    n->state[B]=clamp(n->state[B],-.24f,.24f);
    n->state[L]=clamp(n->state[L],fmaxf(.005f,.001f*CAR_SENSOR_LEAD_MM-.030f),
                      .001f*CAR_SENSOR_LEAD_MM+.030f);
}

/* Propagate F P F' using the three nonidentity rows of F. The X and Y
 * midpoint terms share the same turn increment. Cache J P before writing P. */
static void propagate(HNav *n,float dx,float dy,float sx,float sy,float dw,float db)
{
    float rowX[N],rowY[N],rowA[N];
    for (unsigned k=0;k<N;++k) {
        rowA[k]=dw*n->cov[W][k]+db*n->cov[B][k];
        float middle=n->cov[A][k]+.5f*rowA[k];
        rowX[k]=-dy*middle+sx*n->cov[D][k];
        rowY[k]= dx*middle+sy*n->cov[D][k];
    }
    float xa=dw*rowX[W]+db*rowX[B],ya=dw*rowY[W]+db*rowY[B];
    float xm=rowX[A]+.5f*xa,ym=rowY[A]+.5f*ya;
    n->cov[X][X]+=2*rowX[X]-dy*xm+sx*rowX[D];
    n->cov[X][Y]+=rowX[Y]+rowY[X]+dx*xm+sy*rowX[D];
    n->cov[X][A]+=rowX[A]+rowA[X]+xa;
    n->cov[Y][Y]+=2*rowY[Y]+dx*ym+sy*rowY[D];
    n->cov[Y][A]+=rowY[A]+rowA[Y]+ya;
    n->cov[A][A]+=2*rowA[A]+dw*rowA[W]+db*rowA[B];
    n->cov[Y][X]=n->cov[X][Y]; n->cov[A][X]=n->cov[X][A]; n->cov[A][Y]=n->cov[Y][A];
    for (unsigned k=D;k<N;++k) {
        n->cov[X][k]+=rowX[k]; n->cov[k][X]=n->cov[X][k];
        n->cov[Y][k]+=rowY[k]; n->cov[k][Y]=n->cov[Y][k];
        n->cov[A][k]+=rowA[k]; n->cov[k][A]=n->cov[A][k];
    }
}

float HNav_Predict(HNav *n, float distanceMm, float wheelRad, int gyroValid,
                   float gyroRad, float side)
{
    float ds=distanceMm*.001f;
    if (gyroValid)
    {
        n->wheelWindow+=wheelRad; n->gyroWindow+=gyroRad; n->distanceWindow+=ds;
        if (++n->windowTicks>=18u)
        {
            float h[N]={0}; h[W]=n->wheelWindow; h[B]=n->distanceWindow;
            observe(n,h,n->gyroWindow-h[W]*n->state[W]-h[B]*n->state[B],
                    .011f+.028f*fabsf(n->wheelWindow));
            n->wheelWindow=n->gyroWindow=n->distanceWindow=0; n->windowTicks=0;
        }
    }
    else { n->wheelWindow=n->gyroWindow=n->distanceWindow=0; n->windowTicks=0; }

    float wheelWeight=gyroValid?.015f:1.0f;
    float dw=wheelWeight*wheelRad*side, db=wheelWeight*ds*side;
    float turn=dw*n->state[W]+db*n->state[B]+(1-wheelWeight)*side*gyroRad;
    float mid=n->state[A]+.5f*turn,c,s;
    HMath_SinCos(mid,&s,&c);
    float dx=ds*n->state[D]*c, dy=ds*n->state[D]*s;
    propagate(n,dx,dy,ds*c,ds*s,dw,db);
    float step=fabsf(ds), curve=fabsf(turn);
    n->cov[X][X]+=1.5e-5f*step+1e-8f;
    n->cov[Y][Y]+=1.5e-5f*step+1e-8f;
    n->cov[A][A]+=gyroValid ? 6e-8f+1e-5f*curve : 2.40f*(3e-7f+.00033f*curve+.00008f*step);
    n->cov[D][D]+=1e-8f*step; n->cov[W][W]+=8e-7f*curve; n->cov[B][B]+=2e-6f*step;
    n->state[X]+=dx; n->state[Y]+=dy; n->state[A]+=turn;
    n->sinceUpdate+=step;
    return turn*side;
}

static void pointObservation(HNav *n, float offset, float back, float nx, float ny,
                             float target, float sigma)
{
    float c,s, lead=n->state[L]-back;
    HMath_SinCos(n->state[A],&s,&c);
    float sx=n->state[X]+lead*c-offset*s, sy=n->state[Y]+lead*s+offset*c;
    float h[N]={0};
    h[X]=nx; h[Y]=ny; h[A]=nx*(-lead*s-offset*c)+ny*(lead*c-offset*s);
    h[L]=nx*c+ny*s;
    observe(n,h,target-(nx*sx+ny*sy),sigma);
}

void HNav_Paint(HNav *n, float offsetMm, int entry, float latencyTravelM)
{
    /* Project the delayed optical sample without altering the physical mounting state. */
    float off=offsetMm*.001f;
    if (entry && fabsf(off)<.055f)
    {
        float c,s;
        HMath_SinCos(n->state[A],&s,&c);
        float x=n->state[X]+(n->state[L]-latencyTravelM)*c-off*s;
        if (fabsf(x-1)<.10f) pointObservation(n,off,latencyTravelM,1,0,1.008f,.033f);
    }
    if (!entry && n->sinceUpdate < 0.019f) return;
    n->sinceUpdate=0;
    float c,s;
    HMath_SinCos(n->state[A],&s,&c);
    float sx=n->state[X]+(n->state[L]-latencyTravelM)*c-off*s-1;
    float sy=n->state[Y]+(n->state[L]-latencyTravelM)*s+off*c-.4f;
    float radius=sqrtf(sx*sx+sy*sy);
    if (radius < .15f) return;
    float nx=sx/radius, ny=sy/radius;
    pointObservation(n,off,latencyTravelM,nx,ny,nx+.4f*ny+.4f,0.0060f+.10f*fabsf(off));
}

void HNav_HeadingFix(HNav *n,float measured,float sigma)
{
    float residual=HMath_Wrap(measured-n->state[A]);
    if (fabsf(residual)>0.35000f) return;
    float row[N]={0}; row[A]=1;
    observe(n,row,residual,sigma);
}

void HNav_Exit(HNav *n, float offsetMm, float travelMm)
{
    /* End cap extends past x=1 along the negative tangent. Transport the
     * row back to its last visible sample before using the surveyed endpoint. */
    float off=offsetMm*.001f, back=fmaxf(0,travelMm*.001f);
    pointObservation(n,off,back,1,0,0.993f,0.0140f);
    pointObservation(n,off,back,0,1,0,0.0080f);
    n->state[X]=1-n->state[X];
    n->state[A]=HMath_Wrap(HM_PI-n->state[A]);
    for (unsigned i=0; i<N; ++i)
        for (unsigned j=i+1; j<N; ++j)
            if ((i==X || i==A)!=(j==X || j==A))
                n->cov[i][j]=n->cov[j][i]=-n->cov[i][j];
    n->sinceUpdate=0;
}

/* The parallel chords use a half-turn of the coordinate system. This
 * reflection follows the X reflection already performed at the end cap. */
void HNav_ReflectY(HNav *n)
{
    n->state[Y]=.8f-n->state[Y]; n->state[A]=-n->state[A];
    for (unsigned i=0;i<N;++i)
        for (unsigned j=i+1;j<N;++j)
            if ((i==Y || i==A)!=(j==Y || j==A))
                n->cov[i][j]=n->cov[j][i]=-n->cov[i][j];
}
