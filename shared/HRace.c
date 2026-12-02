#include "HRace.h"
#include "CarConfig.h"
#include "HMath.h"
#include "Grayscale.h"
#include <math.h>
#include <string.h>

#define H_PI     3.14159265f
#define H_RADIUS 400.0f
#define H_SPAN   1000.0f
#define H_LENGTH 1280.62485f
#define H_DX     (H_SPAN / H_LENGTH)
#define H_DY     (2.0f * H_RADIUS / H_LENGTH)
#define RPM_MM_S (H_PI * CAR_WHEEL_DIAMETER_MM / 60.0f)

static float Limit(float v, float a, float b)
{
    return v < a ? a : (v > b ? b : v);
}

void HRace_Start(HRace_t *r, uint8_t laps)
{
    HRace_StartTask(r,laps==4u ? H_TASK4 : H_TASK3);
}

void HRace_StartTask(HRace_t *r,HTask_t task)
{
    memset(r,0,sizeof(*r));
    r->Task=task;
    r->Heading=task<=H_TASK2 ? 0.0f : .67474094f;
    r->Laps=task==H_TASK4 ? 4u : 1u;
    r->Stage=H_CROSS;
    HNav_Start(&r->Nav,r->Heading);
    if (task<=H_TASK2) r->Nav.state[HNAV_Y]=.8f;
    r->Signals=1u;
    r->WheelLimit[0]=r->WheelLimit[1]=CAR_H_STRAIGHT_RPM;
}

static float ArcAngle(float x, float y)
{
    float a = HMath_Atan2(x - H_SPAN, y - H_RADIUS);
    if (a < 0 && y < H_RADIUS) a += 2 * H_PI;
    return Limit(a, 0, H_PI);
}

static void ArcPoint(float a, float *x, float *y)
{
    float s,c;
    HMath_SinCos(a,&s,&c);
    *x=H_SPAN+H_RADIUS*s;
    *y=H_RADIUS*(1+c);
}

/* Two circular tangent transitions meet a single diagonal at equal slope.
 * The first departure starts aligned with the chord; later departures start tangent to the arc. */
static float ChordHeight(float x,unsigned later)
{
    static const float join[2][6]={
    {-99.95120761f,124.93900951f,6.28737822f,5.30054211f,827.36229803f,0.88799688f},
    {0.0f,160.0f,110.99203996f,44.75778957f,819.63793506f,0.96311967f}};
    const float *p=join[later!=0];
    if (x<p[2]) {
        float dx=x-p[0];
        return p[1]-sqrtf(fmaxf(1,160.0f*160.0f-dx*dx));
    }
    if (x<p[4]) return p[3]+p[5]*(x-p[2]);
    float dx=x-H_SPAN;
    if (dx<0) return 2*H_RADIUS-260.0f+sqrtf(fmaxf(1,260.0f*260.0f-dx*dx));
    return H_RADIUS+sqrtf(fmaxf(0,H_RADIUS*H_RADIUS-dx*dx));
}

static void CopyPose(HRace_t *r)
{
    r->X=1000*r->Nav.state[HNAV_X]; r->Y=1000*r->Nav.state[HNAV_Y];
    r->Heading=r->Nav.state[HNAV_HEADING];
}

static int rounded(float value)
{
    return (int)(value+(value>=0 ? .5f : -.5f));
}

static int capDistanceQ5(int x,int y)
{
    /* Coordinates are relative to the top cap, in 1/32 mm. For positive x,
     * the arc drops x^2/800 mm. 41/1024 approximates 32/800 to within 0.1%. */
    int u=x>0 ? ((x+16)>>5) : 0;
    if (u>1024) u=1024;
    int height=y+((u*u*41+512)>>10);
    return (height<0 ? -height : height)+(x < -64 ? -x-64 : 0);
}

static int minimumOnBar(int x,int y,int dx,int dy)
{
    x-=3*dx; y-=3*dy;
    int best=capDistanceQ5(x,y);
    for (unsigned i=1;i<7;++i) {
        x+=dx; y+=dy;
        int miss=capDistanceQ5(x,y);
        if (miss<best) best=miss;
    }
    return best;
}

/* Negative optical observations discard pose hypotheses that predict paint
 * under the bar. Offsets are fixed during a chord so successive white frames
 * refer to the same hypothesized placement and rolling scale. */
static void CrossObservation(HRace_t *r,float ds,int visible,float offset)
{
    if (r->X<740) return;
    r->HypTravel+=fabsf(ds);
    if (r->HypReady && r->HypTravel<11 && !visible) return;
    r->HypTravel=0;
    float c,s,lead=r->Nav.state[HNAV_LEAD]*1000;
    HMath_SinCos(r->Heading,&s,&c);
    float origin=r->Task<=H_TASK2 ? 2*H_RADIUS : 0;
    int x=rounded(Limit(r->X,-4000,4000)*32),leg=rounded(Limit(r->Y-origin,-4000,4000)*32);
    int fx=x+rounded(lead*c*32),fy=leg+rounded(lead*s*32);
    int co=rounded(c*4096),sn=rounded(s*4096),offsetQ=rounded(offset*32);
    static const int angle[2][7]={{-2294,-1529,-765,0,765,1529,2294},{-3932,-2621,-1311,0,1311,2621,3932}};
    static const int halfSquare[2][7]={{80,36,9,0,9,36,80},{236,105,26,0,26,105,236}};
    static const float initial[3][7]={
        {0.54704595f,0.6270903f,0.73457395f,0.88652482f,0.73457395f,0.6270903f,0.54704595f},
        {0.58823529f,0.68181818f,0.81081081f,1.0f,0.81081081f,0.68181818f,0.58823529f},
        {0.54704595f,0.6270903f,0.73457395f,0.88652482f,0.73457395f,0.6270903f,0.54704595f}};
    int early=r->Half==0;
    int scaleX=(1049*x+16384)>>15, scaleY=(1049*leg+16384)>>15;
    int originQ=rounded((origin-2*H_RADIUS)*32);
    float yawRange=early ? .12f : .07f;
    float sum=0,sumAngle=0,sumScale=0;
    for (unsigned a=0;a<7;++a) {
        int theta=angle[early][a],sq=halfSquare[early][a];
        int bx=fx-32000-((sq*fx+theta*fy+16384)>>15);
        int by=fy+originQ+((theta*fx-sq*fy+16384)>>15);
        int pc=co-((sq*co+theta*sn+16384)>>15);
        int ps=sn+((theta*co-sq*sn+16384)>>15);
        int dx=(-ps*512+2048)>>12,dy=(pc*512+2048)>>12;
        if (visible) { bx-=(ps*offsetQ+2048)>>12; by+=(pc*offsetQ+2048)>>12; }
        float angleSum=0;
        for (unsigned bank=0;bank<3;++bank) {
            int k=(int)bank-1, xx=bx+k*scaleX,yy=by+k*scaleY;
            unsigned index=bank*7+a;
            int miss=visible ? capDistanceQ5(xx,yy) : minimumOnBar(xx,yy,dx,dy);
            float likelihood;
            if (visible) {
                float e=miss*(1.0f/512);
                likelihood=.04f+.96f/(1+e*e);
            } else if (miss<=96) likelihood=.24f;
            else if (miss>=480) likelihood=1;
            else likelihood=.24f+(.76f/384)*(miss-96);
            float prior=r->HypReady ? r->Hyp[index] : initial[bank][a];
            float w=fmaxf(.0003f,prior*likelihood);
            r->Hyp[index]=w; sum+=w; angleSum+=w; sumScale+=k*w;
        }
        sumAngle+=((int)a-3)*angleSum;
    }
    r->HypReady=1;
    float inv=1/sum;
    for (unsigned k=0;k<21;++k) r->Hyp[k]*=21*inv;
    r->HypAngle=sumAngle*(yawRange/3)*inv; r->HypScale=sumScale*(.032f*inv);
}

static void CorrectCrossPose(HRace_t *r,float gain)
{
    float a=gain*r->HypAngle, d=gain*r->HypScale;
    float x=r->X, y=r->Y-(r->Task<=H_TASK2 ? 2*H_RADIUS : 0);
    r->X=x+x*d-y*a; r->Y=r->Y+y*d+x*a; r->Heading+=a;
}

/* Express the recent paint contacts in the moving axle frame. A chord
 * ending at the surveyed cap gives a heading measurement independent of
 * absolute wheel odometry. Store only narrow, confirmed readings. */
static void TransportExitPaint(HRace_t *r,float ds,float dw)
{
    float sq=dw*dw, cs=1-.5f*sq, sn=dw*(1-sq/6);
    float dx=ds*(1-sq/6),dy=.5f*ds*dw;
    for (unsigned i=0;i<r->paintHistoryCount;++i) {
        float x=r->paintHistory[i][0],y=r->paintHistory[i][1];
        r->paintHistory[i][0]=cs*x+sn*y-dx;
        r->paintHistory[i][1]=cs*y-sn*x+dy;
        r->paintHistory[i][2]+=fabsf(ds);
    }
    if (r->haveRecentPaint) {
        float x=r->recentPaintX,y=r->recentPaintY;
        r->recentPaintX=cs*x+sn*y-dx;
        r->recentPaintY=cs*y-sn*x+dy;
    }
}

static void RememberExitPaint(HRace_t *r,float offset,float ds)
{
    float x=1000*r->Nav.state[HNAV_LEAD]-0.9f*fmaxf(0,ds);
    r->recentPaintX=x; r->recentPaintY=offset; r->haveRecentPaint=1;
    if (r->paintHistoryCount && r->paintHistory[r->paintHistoryCount-1][2]<36.0f) return;
    if (r->paintHistoryCount==5u) {
        for (unsigned i=1;i<5;++i) memcpy(r->paintHistory[i-1],r->paintHistory[i],sizeof(r->paintHistory[0]));
        --r->paintHistoryCount;
    }
    float *point=r->paintHistory[r->paintHistoryCount++];
    point[0]=x; point[1]=offset; point[2]=0;
}

static void ObserveExitHeading(HRace_t *r)
{
    float angles=0,weight=0;
    if (!r->haveRecentPaint || r->UnseenMm>42 || r->paintHistoryCount<3u) return;
    for (unsigned i=0;i<r->paintHistoryCount;++i) {
        float x=r->recentPaintX-r->paintHistory[i][0], y=r->recentPaintY-r->paintHistory[i][1];
        float length=sqrtf(x*x+y*y);
        if (length<85.0f || length>180.0f || x<.65f*length) continue;
        /* For this clockwise local arc the endpoint tangent rotates through
         * half the chord angle relative to the direction of travel. */
        float half=length/(2*H_RADIUS);
        float relative=HMath_Atan2(y,x)-half*(1+half*half/6);
        angles+=length*relative; weight+=length;
    }
    if (weight>0) {
        float measured=-H_PI+.009f-angles/weight;
        HNav_HeadingFix(&r->Nav,measured,0.032f);
    }
}

static void LeaveArc(HRace_t *r)
{
    if (r->hadGyro && r->Nav.calibrated) ObserveExitHeading(r);
    r->paintHistoryCount=r->haveRecentPaint=0;
    HNav_Exit(&r->Nav,r->LastOffset,r->UnseenMm+0.9f*fmaxf(0,r->LastBase)*RPM_MM_S/CAR_CONTROL_HZ);
    if (r->Task==H_TASK2) HNav_ReflectY(&r->Nav);
    CopyPose(r);
    r->HaveOffset=0; r->OpticalRate=0;
    r->HypReady=0; r->HypAngle=r->HypScale=0; r->HypTravel=0;
    ++r->Half;
    r->StageTicks = r->BlankTicks = r->PaintTicks = 0u;
    r->Along = 0;
    if (r->Half == 2u * r->Laps) r->Stage = H_STOPPING;
    else { r->Stage = H_CROSS; ++r->Signals; }
}

void HRace_Step(HRace_t *r, const float rpm[2], const uint16_t duty[2],
                uint8_t visible, float position, uint8_t gyroValid, float rightDps,
                uint8_t pace, float target[2])
{
    const float dt = 1.0f / CAR_CONTROL_HZ;
    int horizontal=r->Task<=H_TASK2;
    float length=horizontal ? H_SPAN : H_LENGTH;
    float side=(horizontal || (r->Half & 1u)) ? -1.0f : 1.0f;
    float ds = (rpm[0] + rpm[1]) * (0.5f * RPM_MM_S * dt);
    float wheelYaw = (rpm[0] - rpm[1]) * RPM_MM_S / CAR_AXLE_TRACK_MM;
    /* Estimate transient yaw slip from measured wheel acceleration. Leave the
     * gyro-trained wheel model intact after a previously healthy sensor drops. */
    if (gyroValid) r->hadGyro=1u;
    float turnScale=r->Nav.state[HNAV_TURN_SCALE];
    float speedMps=ds*.001f*CAR_CONTROL_HZ;
    float nominal=turnScale*wheelYaw+r->Nav.state[HNAV_WHEEL_BIAS]*speedMps;
    r->filteredWheelYaw+=.23f*(nominal-r->filteredWheelYaw);
    if (!r->hadGyro && r->Nav.calibrated) {
        float adjust=(.0105f+.088f*Limit(speedMps-.29f,-.35f,.90f))*wheelYaw
                     -.289f*(nominal-r->filteredWheelYaw);
        wheelYaw+=adjust/turnScale;
    }
    float turn = HNav_Predict(&r->Nav,ds,wheelYaw*dt,gyroValid,rightDps*(H_PI/180.0f)*dt,side);
    r->YawRate += .35f*(turn/dt-r->YawRate);
    CopyPose(r);
    r->Along += ds;
    ++r->StageTicks;
    target[0] = target[1] = 0;
    if (r->Stage == H_STOPPING)
    {
        if (fabsf(rpm[0]) < 6 && fabsf(rpm[1]) < 6) ++r->StillTicks;
        else r->StillTicks = 0;
        if (r->StillTicks >= CAR_CONTROL_HZ/8u) { r->Stage = H_FINISHED; ++r->Signals; }
        else if (r->StageTicks > 5u*CAR_CONTROL_HZ) r->Stage = H_NO_CONTACT;
        return;
    }
    if (r->Stage == H_FINISHED || r->Stage == H_NO_CONTACT) return;
    float c,s;
    float offset = side * position * ((GRAY_CHANNELS-1) * 0.5f * CAR_SENSOR_PITCH_MM);
    if (r->Stage==H_CROSS) {
        CrossObservation(r,ds,visible,offset);
        CorrectCrossPose(r,0.8f);
    }
    HMath_SinCos(r->Heading,&s,&c);
    float progress=horizontal ? r->X : r->X*H_DX+r->Y*H_DY;
    float a = ArcAngle(r->X, r->Y);
    if (r->Stage == H_CROSS)
    {
        if (visible && progress > length-240) {
            if (!r->PaintTicks) r->firstHit=offset;
            ++r->PaintTicks;
        }
        else r->PaintTicks = 0;
        if (r->Task==H_TASK1) {
            if (r->PaintTicks>=2u && !r->straightStopMm)
                r->straightStopMm=r->Along+1000*r->Nav.state[HNAV_LEAD]-16;
            if ((r->straightStopMm && r->Along>=r->straightStopMm) ||
                (!r->straightStopMm && progress>=990) || r->Along>1100) {
                r->Stage=H_STOPPING; r->StageTicks=0;
                return;
            }
        }
        else if (r->PaintTicks >= 2u)
        {
            CopyPose(r);
            CorrectCrossPose(r,0.45f);
            r->Nav.state[HNAV_X]=r->X*.001f; r->Nav.state[HNAV_Y]=r->Y*.001f;
            r->Nav.state[HNAV_HEADING]=r->Heading;
            if (!horizontal) {
                unsigned leg=r->Half&1u;
                /* Average the two confirming frames. The opposite chord shares part of the mounting bias. */
                float miss=Limit(.5f*(r->firstHit+offset),-50,50);
                r->entryTrim[leg]=Limit(.77f*r->entryTrim[leg]+.80f*miss,-72.0f,72.0f);
                r->entryTrim[leg^1u]=Limit(r->entryTrim[leg^1u]+.35f*miss,-72.0f,72.0f);
            }
            r->Stage = H_ARC;
            r->StageTicks = 0;
            r->Along = 0;
            r->EntryNotice=1;
        }
        else if (progress > length+220 || r->StageTicks > 14u*CAR_CONTROL_HZ)
        { r->Stage = H_NO_CONTACT; return; }
    }
    if (r->Stage == H_ARC)
    {
#if CAR_H_FAST_PLAN
        if (r->EntryNotice && r->Along>=(r->hadGyro ? 13.0f : 34.0f)) { r->EntryNotice=0; ++r->Signals; }
#else
        if (r->EntryNotice && r->Along>=(r->hadGyro ? 18.0f : 34.0f)) { r->EntryNotice=0; ++r->Signals; }
#endif
        if (a>2.15f && r->hadGyro) {
            TransportExitPaint(r,ds*r->Nav.state[HNAV_DISTANCE_SCALE],turn*side);
            if (visible && fabsf(offset)<58) RememberExitPaint(r,offset,ds);
        }
        if (visible)
        {
            float lag=fminf(.016f,0.9f*fmaxf(0,ds)*.001f);
            HNav_Paint(&r->Nav,offset,!r->HaveOffset,lag);
            CopyPose(r);
            HMath_SinCos(r->Heading,&s,&c); a=ArcAngle(r->X,r->Y);
            r->UnseenMm=0;
            if (r->HaveOffset)
            {
                float rate=Limit((offset-r->LastOffset)*CAR_CONTROL_HZ,-600,600);
                r->OpticalRate += .23f*(rate-r->OpticalRate);
            }
            r->HaveOffset=1;
            r->LastOffset = offset;
            r->BlankTicks = 0;
        }
        else { ++r->BlankTicks; r->UnseenMm+=ds; }
        float projectedX=r->X+c*1000*r->Nav.state[HNAV_LEAD]-s*r->LastOffset;
        if (r->BlankTicks >= 3u && a > 2.55f && r->Along > 870 && projectedX<H_SPAN+70.0f)
        {
            LeaveArc(r);
            /* Hold previous forward demand for the transition tick. */
            if (r->Stage == H_CROSS) { target[0] = fmaxf(0,rpm[0]); target[1] = fmaxf(0,rpm[1]); }
            return;
        }
        unsigned blankLimit=r->HaveOffset && r->Along<245.0f ? 58u : CAR_CONTROL_HZ/5u;
        if (r->BlankTicks > blankLimit || r->Along > 1650 ||
            r->StageTicks > 14u*CAR_CONTROL_HZ) { r->Stage = H_NO_CONTACT; return; }
    }
    /* Pure pursuit on the unpainted chord. Preview the tangent transition
     * at its end. On paint blend geometry with the measured line intersection. */
    float v = 0.5f * (rpm[0]+rpm[1]) * RPM_MM_S;
#if CAR_H_FAST_PLAN
    if (gyroValid) r->recentGyro=1;
    else r->recentGyro=fmaxf(0,r->recentGyro-.020f);
    float modelYaw=wheelYaw*r->Nav.state[HNAV_TURN_SCALE]+.001f*v*r->Nav.state[HNAV_WHEEL_BIAS];
    float residual=fabsf(modelYaw-r->YawRate);
    float risk=gyroValid ? Limit((residual-.24f)/1.15f,0,1) : 0;
    if (r->Stage==H_ARC && r->Along<200) {
        float err=visible ? fabsf(offset+9) : 46.0f;
        r->priorEntryLoad+=.10f*(Limit((err-17)/35,0,1)-r->priorEntryLoad);
    }
    risk=fmaxf(risk,.72f*r->priorEntryLoad);
    float gain=risk>r->confidenceLoss ? .12f : 0.008f;
    r->confidenceLoss+=gain*(risk-r->confidenceLoss);
#endif
    float look = Limit(118.0f + 0.1f*v, 120, 195);
    if (r->Stage == H_CROSS && (progress < 180 || progress > length-360)) look = (progress > length-360 && !horizontal) ? 150.0f : 210;
#if CAR_H_FAST_PLAN
    float gx, gy, cruise = 265.0f;
#else
    float gx, gy, cruise = CAR_H_STRAIGHT_RPM;
#endif
    int wheelPreview=!r->hadGyro;
    float steerX=r->X,steerY=r->Y,steerC=c,steerS=s;
    float predict=(!horizontal && r->Stage==H_CROSS) ? 0.08f : 0.0416f;
    float forward=fmaxf(0,v)*r->Nav.state[HNAV_DISTANCE_SCALE];
    if (wheelPreview) {
        float yawDelta=Limit(side*r->YawRate*predict,-.45f,.45f);
        float travel=forward*predict;
        steerX+=travel*(c-.5f*yawDelta*s);
        steerY+=travel*(s+.5f*yawDelta*c);
        HMath_SinCos(r->Heading+yawDelta,&steerS,&steerC);
    }
    float steerProg=horizontal ? steerX : steerX*H_DX+steerY*H_DY;
    if (wheelPreview && !horizontal && r->Stage==H_CROSS) look=Limit(113.0f+0.13f*forward,113.0f,315.0f);
    if (r->Stage == H_CROSS)
    {
        float goal = steerProg + look;
        if (horizontal) {
            gx=goal; gy=2*H_RADIUS;
            if (r->Task==H_TASK2 && goal>length)
                ArcPoint((goal-length)/H_RADIUS,&gx,&gy);
        }
        else {
            float u=H_DX*goal-H_SPAN;
            gx=H_SPAN+u;
            if (wheelPreview) gy=ChordHeight(gx,r->Half);
            else {
                float bias=r->Half ? -5.0f : -12.0f;
                const float span=340, slope=-.080f, recovery=235;
                if (u < 0) {
                    float t=Limit(1+u/span,0,1);
                    float shape=t*t*(3-2*t);
                    gy=2*H_RADIUS+.8f*u-bias*shape+span*(slope-.8f)*t*t*(t-1);
                } else {
                    float t=Limit(u/recovery,0,1);
                    float e=(1-t)*(1-t)*(-bias*(1+2*t)+slope*recovery*t);
                    float circular=fmaxf(0,H_RADIUS*H_RADIUS-u*u);
                    gy=H_RADIUS+sqrtf(circular)+e;
                }
            }
            float ramp=Limit(1+u/600.0f,0,1);
            float taper=Limit(1-u/145.0f,0,1);
            gy+=r->entryTrim[r->Half&1u]*ramp*ramp*(3-2*ramp)*taper*taper*(3-2*taper);
        }
#if CAR_H_FAST_PLAN
        float distance=fmaxf(0,length-progress-CAR_SENSOR_LEAD_MM-20.0f);
        float joining=115.0f*RPM_MM_S;
        cruise=fminf(cruise,sqrtf(joining*joining+2*670.0f*distance)/RPM_MM_S);
#else
        if (progress > length-260) cruise = 95.0f;
#endif
        if (r->Task==H_TASK1) {
            float left=r->straightStopMm ? r->straightStopMm-r->Along : 990-progress;
            cruise=fminf(cruise,sqrtf(65*65+2*310*fmaxf(0,left))/RPM_MM_S);
        }
    }
    else
    {
        float ahead = (wheelPreview ? ArcAngle(steerX,steerY) : a) + look/H_RADIUS;
        if (ahead <= H_PI) ArcPoint(ahead, &gx, &gy);
        else { gx = H_SPAN-(ahead-H_PI)*H_RADIUS; gy = 0; }
#if CAR_H_FAST_PLAN
        cruise = 200.0f;
        if (r->Half+1u < 2u*r->Laps) {
            float left=fmaxf(0,(H_PI-a)*H_RADIUS-CAR_SENSOR_LEAD_MM-18);
            float joining=148.0f*RPM_MM_S;
            cruise=fminf(cruise,sqrtf(joining*joining+2*670.0f*left)/RPM_MM_S);
        }
#else
        cruise = CAR_H_ARC_RPM;
#endif
        if (r->Half + 1u == 2u*r->Laps)
        {
            float remaining = fmaxf(0,(H_PI-a)*H_RADIUS - CAR_SENSOR_LEAD_MM);
            float braking = sqrtf(85.0f*85.0f + 2*230.0f*remaining)/RPM_MM_S;
            cruise = fminf(cruise,braking);
        }
    }
    float ex = gx-steerX, ey = gy-steerY;
    float curvature = 2*(-steerS*ex+steerC*ey)/fmaxf(1600,ex*ex+ey*ey);
    if (r->Stage == H_ARC && visible)
    {
        float aheadOffset = offset + Limit(0.045f*r->OpticalRate,-25,25);
        float optical = 2*aheadOffset / (CAR_SENSOR_LEAD_MM*CAR_SENSOR_LEAD_MM + offset*offset);
        curvature = 0.18f*curvature + 0.47f*optical - 0.35f/H_RADIUS;
        float capture=Limit(1-r->Along/155.0f,0,1);
        float attitude=HMath_Wrap(r->Heading+a);
        float joinCurve=-1/H_RADIUS-.012f*attitude+.000083f*(offset+9.0f);
        curvature += capture*(joinCurve-curvature);
    }
    if (r->Stage==H_ARC && !visible && r->HaveOffset && r->Along<180.0f) {
        float attitude=HMath_Wrap(r->Heading+a);
        float projected=Limit(r->LastOffset+.035f*r->OpticalRate,-67,67);
        float recover=-1/H_RADIUS-.013f*attitude+.000105f*(projected+6);
        float mix=0.8f*Limit(1-r->UnseenMm/155.0f,.12f,1);
        curvature+=mix*(recover-curvature);
        cruise=fminf(cruise,92.0f);
    }
    if (wheelPreview && r->Stage==H_ARC && visible) {
        float alignment=HMath_Wrap(r->Heading+a);
        float alongCircle=-1/H_RADIUS-.0065f*alignment+.000065f*(offset+9);
        curvature+=0.35f*(alongCircle-curvature);
    }
    float physicalCurve = side*curvature;
    float groundSpeed=r->Nav.calibrated ? v*r->Nav.state[HNAV_DISTANCE_SCALE] : v;
    if (groundSpeed > 100) physicalCurve += (wheelPreview ? .20f : .55f)*(physicalCurve-r->YawRate/groundSpeed);
    if (r->Nav.calibrated) {
        /* Invert measured wheel yaw = W*differential + B*nominal distance. */
        physicalCurve=(r->Nav.state[HNAV_DISTANCE_SCALE]*physicalCurve-
                       .001f*r->Nav.state[HNAV_WHEEL_BIAS])/r->Nav.state[HNAV_TURN_SCALE];
    }
    float split = Limit(physicalCurve * (CAR_AXLE_TRACK_MM*0.5f), -0.94f, 0.94f);
#if CAR_H_FAST_PLAN
    float lateralSpeedLimit=sqrtf(1400.0f/fmaxf(.0004f,fabsf(physicalCurve)))/RPM_MM_S;
    /* Use the leading uncertainty on the remaining white segment. Wheel-only
     * travel and a slipping or uncertain entry spend the speed reserve first. */
    float gyroConfidence=r->recentGyro;
    if (!horizontal) {
        float blind=Limit((length-progress)*.001f,0,1.28f);
        float var=r->Nav.cov[HNAV_HEADING][HNAV_HEADING];
        float scatter=Limit((1000.0f*blind*sqrtf(fmaxf(0,var))-23.0f)/42.0f,0,1);
        float reserve=(1-gyroConfidence)*(0.21f+0.22f*scatter)+0.12f*r->confidenceLoss;
        if (r->Stage==H_ARC) reserve*=.75f;
        float constrained=r->Stage==H_CROSS ? 198.0f : 155.0f;
        float limit=constrained+95.0f*gyroConfidence;
        if (r->Stage==H_CROSS && length-progress<280) limit=fminf(limit,106.0f+95.0f*gyroConfidence);
        cruise=fminf(cruise*(1-Limit(reserve,0,.50f)),limit);
        cruise*=1+0.065f*gyroConfidence*(1-r->confidenceLoss);
    }
    float base = fminf(cruise,lateralSpeedLimit)*(pace*.01f);
#else
    float base = cruise * (pace*0.01f);
#endif
    for (unsigned i=0; i<2; ++i)
    {
        /* Estimate the usable wheel speed at the PWM limit from near-steady
         * loaded wheels. This leaves differential authority on a weaker motor. */
#if CAR_H_FAST_PLAN
        float last=r->SmoothWheel[i];
        r->SmoothWheel[i]+=.18f*(rpm[i]-last);
        r->SmoothDuty[i]+=.18f*((float)duty[i]-r->SmoothDuty[i]);
        float slew=(r->SmoothWheel[i]-last)*CAR_CONTROL_HZ;
        if (r->SmoothDuty[i] > CAR_H_PWM_LIMIT*.47f && r->SmoothWheel[i] > 64 && fabsf(slew)<135.0f)
        {
            float terminal=(r->SmoothWheel[i]+0.072f*slew)*(CAR_H_PWM_LIMIT-34.0f)/
                           fmaxf(100,r->SmoothDuty[i]-34.0f);
            terminal=Limit(terminal,72,350);
            r->WheelLimit[i] += .033f*(terminal-r->WheelLimit[i]);
        }
#else
        if (duty[i] > 390u && rpm[i] > 65 && fabsf(rpm[i]-r->LastRpm[i]) < 13)
        {
            float estimate = Limit(rpm[i] * CAR_H_PWM_LIMIT / duty[i], 85, 300);
            r->WheelLimit[i] += 0.035f * (estimate-r->WheelLimit[i]);
        }
        r->LastRpm[i] = rpm[i];
#endif
        float ratio = i == 0 ? 1.0f+split : 1.0f-split;
#if CAR_H_FAST_PLAN
        base = fminf(base, 1.065f*r->WheelLimit[i] / ratio);
#else
        base = fminf(base, 0.97f*r->WheelLimit[i] / ratio);
#endif
    }
#if CAR_H_FAST_PLAN
    base=Limit(base,r->LastBase-670.0f/(RPM_MM_S*CAR_CONTROL_HZ),
                    r->LastBase+1000.0f/(RPM_MM_S*CAR_CONTROL_HZ));
#else
    base=fminf(base,r->LastBase+650.0f/(RPM_MM_S*CAR_CONTROL_HZ));
#endif
    r->LastBase=base;
    target[0] = base*(1+split);
    target[1] = base*(1-split);
}
