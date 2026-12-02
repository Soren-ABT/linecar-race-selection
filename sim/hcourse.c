#include "hcourse.h"
#include "Grayscale.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define ARC_SAMPLES 64u
#define PI 3.14159265358979323846
/* A,C,B,D in travel order. The user can replace the legacy footprint with
 * the measured projection of the actual chassis, wheels and sensor bar. */
static const double vertexX[] = {0,1,1,0}, vertexY[] = {0,.8,0,.8};
static double arcX[2][ARC_SAMPLES+1], arcY[ARC_SAMPLES+1];

typedef struct { double rear,front,left,right; } BodyRect;
static BodyRect parts[64]={{-.110,.110,-.075,.075}},bounds={-.110,.110,-.075,.075};
static unsigned partCount=1;

void HCourse_OutlineSize(double *lengthMm,double *widthMm)
{
    *lengthMm=1000*(bounds.front-bounds.rear); *widthMm=1000*(bounds.right-bounds.left);
}

int HCourse_LoadOutline(const char *filename)
{
    FILE *f=fopen(filename,"rb");
    if (!f) { perror(filename); return 0; }
    char line[220]={0};
    BodyRect input[64],box={1,-1,1,-1};
    unsigned n=0;
    int ok=fgets(line,sizeof(line),f)!=NULL;
    line[strcspn(line,"\r\n")]='\0';
    ok=ok && !strcmp(line,"part,rear_mm,front_mm,left_mm,right_mm");
    while (ok && fgets(line,sizeof(line),f)) {
        BodyRect r; char name[64],extra;
        if (n>=64 || sscanf(line,"%63[^,],%lf,%lf,%lf,%lf %c",name,&r.rear,&r.front,&r.left,&r.right,&extra)!=5 ||
            !(r.rear>=-500 && r.front<=500 && r.left>=-500 && r.right<=500 &&
              r.rear<r.front && r.left<r.right)) { ok=0; break; }
        r.rear*=.001; r.front*=.001; r.left*=.001; r.right*=.001;
        input[n++]=r; box.rear=fmin(box.rear,r.rear); box.front=fmax(box.front,r.front);
        box.left=fmin(box.left,r.left); box.right=fmax(box.right,r.right);
    }
    if (ferror(f)) ok=0;
    fclose(f);
    if (!ok || !n) return 0;
    memcpy(parts,input,n*sizeof(*input)); partCount=n; bounds=box;
    return 1;
}

static double rectMiss(BodyRect rect,double x,double y)
{
    double ex=fmax(0,fmax(rect.rear-x,x-rect.front)),ey=fmax(0,fmax(rect.left-y,y-rect.right));
    return ex*ex+ey*ey;
}

static double FootprintMiss(double dx, double dy, double c, double s)
{
    double x=dx*c+dy*s,y=-dx*s+dy*c;
    double best=rectMiss(parts[0],x,y);
    for (unsigned i=1;best>0 && i<partCount;++i) best=fmin(best,rectMiss(parts[i],x,y));
    return best;
}

static int touches(double dx,double dy,double c,double s,double halfWidth)
{
    double x=dx*c+dy*s,y=-dx*s+dy*c;
    if (x<bounds.rear-halfWidth || x>bounds.front+halfWidth ||
        y<bounds.left-halfWidth || y>bounds.right+halfWidth) return 0;
    double limit=halfWidth*halfWidth;
    for (unsigned i=0;i<partCount;++i) if (rectMiss(parts[i],x,y)<=limit) return 1;
    return 0;
}

typedef struct { double x,y; } Vertex;

/* A painted half-circle is the union of a half-annulus and two round end caps.
 * Clip each chassis rectangle to the arc half-plane. Its continuous radial
 * extent includes every distance between the nearest and farthest point. */
static int continuousArc(double x,double y,double c,double s,unsigned side,double half)
{
    double centre=side ? 0 : 1, sign=side ? -1 : 1;
    if (touches(centre-x,-y,c,s,half) || touches(centre-x,.8-y,c,s,half)) return 1;
    double dx=x-centre,dy=y-.4,ux=-c*dx-s*dy,uy=s*dx-c*dy;
    double outer=(.4+half)*(.4+half),inner=(.4-half)*(.4-half);
    for (unsigned p=0;p<partCount;++p) {
        BodyRect r=parts[p];
        double xx[4]={r.rear,r.front,r.front,r.rear};
        double yy[4]={r.left,r.left,r.right,r.right};
        Vertex vertex[4],clipped[6];
        for (unsigned i=0;i<4;++i) {
            vertex[i].x=sign*(dx+c*xx[i]-s*yy[i]);
            vertex[i].y=dy+s*xx[i]+c*yy[i];
        }
        unsigned n=0;
        for (unsigned i=0;i<4;++i) {
            Vertex a=vertex[(i+3)%4],b=vertex[i];
            if ((a.x<0)!=(b.x<0)) {
                double f=a.x/(a.x-b.x);
                clipped[n++]=(Vertex){0,a.y+f*(b.y-a.y)};
            }
            if (b.x>=0) clipped[n++]=b;
        }
        if (!n) continue;
        double near2=rectMiss(r,ux,uy)==0 ? 0 : 100, far2=0;
        for (unsigned i=0;i<n;++i) {
            Vertex a=clipped[i],b=clipped[(i+1)%n];
            double ex=b.x-a.x,ey=b.y-a.y,length2=ex*ex+ey*ey;
            double t=length2>0 ? fmax(0,fmin(1,-(a.x*ex+a.y*ey)/length2)) : 0;
            double px=a.x+t*ex,py=a.y+t*ey;
            near2=fmin(near2,px*px+py*py);
            far2=fmax(far2,a.x*a.x+a.y*a.y);
        }
        if (near2<=outer && far2>=inner) return 1;
    }
    return 0;
}

void HCourse_TestOutline(void)
{
    BodyRect original=parts[0];
    parts[0]=(BodyRect){-.10,.10,-.04,.04}; parts[1]=(BodyRect){.06,.08,-.07,.07};
    bounds=(BodyRect){-.10,.10,-.07,.07}; partCount=2;
    assert(FootprintMiss(.07,.06,1,0)==0 && FootprintMiss(-.07,.06,1,0)>.00039);
    assert(touches(-.06,.07,0,1,.001) && !touches(-.06,-.07,0,1,.010));
    assert(!touches(.105,.045,1,0,.006) && touches(.105,.045,1,0,.008));
    parts[0]=bounds=(BodyRect){-.0002,.0002,-.0002,.0002}; partCount=1;
    double angle=PI*17.5/ARC_SAMPLES;
    double px=1+.4*sin(angle),py=.4*(1+cos(angle));
    assert(continuousArc(px,py,1,0,0,.001));
    assert(!continuousArc(px+.006*sin(angle),py+.006*cos(angle),1,0,0,.001));
    assert(continuousArc(-.4,.4,0,1,1,.009) && !continuousArc(.4,.4,0,1,1,.009));
    assert(continuousArc(.995,.8,1,0,0,.009) && !continuousArc(.98,.8,1,0,0,.009));
    parts[0]=bounds=original; partCount=1;
}

double HCourse_PointMiss(double x, double y, double c, double s, unsigned vertex)
{
    return sqrt(FootprintMiss(vertexX[vertex]-x,vertexY[vertex]-y,c,s));
}

static int Black(double x, double y, double half)
{
    /* Only the two outward half-circles are printed. Each has round end caps. */
    double side = x > .5 ? 1 : -1;
    double dx = (x - (side > 0 ? 1 : 0))*side;
    if (dx < -half) return 0;
    if (dx < 0) return dx*dx + fmin(y*y,(y-.8)*(y-.8)) <= half*half;
    double radius2 = dx*dx+(y-.4)*(y-.4);
    return radius2 >= (.4-half)*(.4-half) && radius2 <= (.4+half)*(.4+half);
}

uint16_t HCourse_Optical(double x, double y, double heading, double lead, double pitch, double width)
{
    double c = cos(heading), s = sin(heading);
    uint16_t bits = 0;
    for (unsigned i=0; i<GRAY_CHANNELS; ++i)
    {
        double offset = (i-(GRAY_CHANNELS-1)*.5)*pitch;
        if (Black(x+c*lead-s*offset,y+s*lead+c*offset,width*.5)) bits |= 1u<<i;
    }
    return bits;
}

void HCourse_Judge(HJudge *j, double x, double y, double heading, double width,
                   unsigned signals, unsigned laps)
{
    HCourse_JudgeTask(j,x,y,heading,width,signals,laps==4u ? 4u : 3u);
}

unsigned HCourse_Gates(unsigned task)
{
    return task==1u ? 1u : (task==4u ? 16u : 4u);
}

/* Names in vertexX/vertexY are A,C,B,D. Task 2 visits A,B,C,D instead. */
static unsigned gateVertex(unsigned phase,unsigned task)
{
    static const unsigned oval[]={0,2,1,3};
    return task<=2 ? oval[phase%4] : phase%4;
}

void HCourse_JudgeTask(HJudge *j,double x,double y,double heading,double width,
                       unsigned signals,unsigned task)
{
    double c = cos(heading), s = sin(heading);
    if (arcY[0] == 0)
        for (unsigned i=0; i<=ARC_SAMPLES; ++i)
        {
            double a = PI*i/ARC_SAMPLES;
            arcY[i] = .4*(1+cos(a));
            arcX[0][i] = 1+.4*sin(a);
            arcX[1][i] = -.4*sin(a);
        }
    while (j->signals < signals)
    {
        j->signalMiss = fmax(j->signalMiss,HCourse_PointMiss(x,y,c,s,gateVertex(j->signals,task)));
        ++j->signals;
    }
    if (j->gates >= HCourse_Gates(task)) return;
    unsigned next=gateVertex(j->gates+1,task);
    if ((j->gates & 1u) == 0u)
    {
        unsigned from=gateVertex(j->gates,task);
        double dx=vertexX[next]-vertexX[from],dy=vertexY[next]-vertexY[from];
        double rx=x-vertexX[from],ry=y-vertexY[from],len2=dx*dx+dy*dy;
        double along=rx*dx+ry*dy;
        if (along>=0 && along<=len2) {
            double cross=rx*dy-ry*dx,miss2=cross*cross/len2;
            j->chordPeak=fmax(j->chordPeak,sqrt(miss2));
            j->chordSumSquared+=miss2; ++j->chordSamples;
        }
        if (HCourse_PointMiss(x,y,c,s,next) == 0) { ++j->gates; j->arcSample = 0; }
        return;
    }
    /* Enforce ordered passage along the entire painted half-circle as well as
     * continued contact. The referee never receives the controller's phase. */
    unsigned side = (j->gates%4 == 1) ? 0u : 1u;
    int touching = 0;
    for (unsigned i=0; i<=ARC_SAMPLES; ++i) {
        double yRef=task==2 && side==0 ? .8-arcY[i] : arcY[i];
        if (touches(arcX[side][i]-x,yRef-y,c,s,.5*width))
        {
            touching = 1;
            if (i == j->arcSample) ++j->arcSample;
        }
    }
    if (!touching) {
        if (continuousArc(x,y,c,s,side,.5*width)) ++j->betweenArcSamples;
        else j->offPaint = 1;
    }
    if (j->arcSample > ARC_SAMPLES && HCourse_PointMiss(x,y,c,s,next) == 0) ++j->gates;
}
