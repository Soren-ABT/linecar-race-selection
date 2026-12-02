#include "floor_grid.h"
#include "Grayscale.h"
#include <assert.h>
#include <math.h>
#include <string.h>

#define CELL .040
#define BUCKETS 4096
#define MAX_POINTS 23000
typedef struct { double x,y; int next; } Paint;
static int heads[BUCKETS],count;
static Paint ink[MAX_POINTS];

static unsigned bucket(int ix,int iy)
{
    return (((unsigned)ix*2654435761u)^((unsigned)iy*2246822519u))&(BUCKETS-1);
}

static void add(double x,double y)
{
    unsigned k=bucket((int)floor(x/CELL),(int)floor(y/CELL));
    assert(count<MAX_POINTS);
    ink[count]=(Paint){x,y,heads[k]};
    heads[k]=count++;
}

void Floor_Build(const Point *path,int size,double spacing,int addMarks)
{
    memset(heads,-1,sizeof(heads)); count=0;
    for (int i=0;i<size;++i) {
        double s=i*spacing,x=path[i].x,y=path[i].y;
        if (!addMarks || s<2.58 || s>2.607) add(x,y);
        if (!addMarks || i+1>=size) continue;
        double dx=path[i+1].x-x,dy=path[i+1].y-y;
        double norm=hypot(dx,dy),nx=-dy/norm,ny=dx/norm;
        if ((s>1.23 && s<1.38) || (s>3.08 && s<3.30))
            add(x+.048*nx,y+.048*ny);
        if (s>4.13 && s<4.33) add(x-.048*nx,y-.048*ny);
        if ((int)(4.79/spacing)==i)
            for (int j=-24;j<=24;++j) add(x+j*.003*nx,y+j*.003*ny);
    }
}

static int painted(double x,double y,double radius)
{
    int loX=(int)floor((x-radius)/CELL),hiX=(int)floor((x+radius)/CELL);
    int loY=(int)floor((y-radius)/CELL),hiY=(int)floor((y+radius)/CELL);
    for (int ix=loX;ix<=hiX;++ix)
        for (int iy=loY;iy<=hiY;++iy)
            for (int n=heads[bucket(ix,iy)];n>=0;n=ink[n].next) {
                double dx=x-ink[n].x,dy=y-ink[n].y;
                if (dx*dx+dy*dy<=radius*radius) return 1;
            }
    return 0;
}

uint16_t Floor_Row(double x,double y,double heading,double pitch,double width)
{
    double nx=-sin(heading),ny=cos(heading);
    uint16_t mask=0;
    for (unsigned i=0;i<GRAY_CHANNELS;++i) {
        double across=(i-(GRAY_CHANNELS-1)*.5)*pitch;
        if (painted(x+across*nx,y+across*ny,width*.5)) mask|=(uint16_t)(1u<<i);
    }
    return mask;
}
