#include "printed_track.h"
#include "Grayscale.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void Printed_Free(PrintedTrack *track)
{
    free(track->white);
    memset(track,0,sizeof(*track));
}

static int scorePath(PrintedTrack *map, Point *guide, int count, double scale, double step,
                     Point *out,size_t capacity,int *size,int *finish)
{
    map->originX=guide[0].x; map->originY=guide[0].y;
    /* A short chord on the starting straight removes subpixel tangent noise. */
    double dx=guide[8].x-guide[0].x, dy=guide[8].y-guide[0].y;
    double length=hypot(dx,dy);
    if (length < 1.0) return 0;
    map->forwardX=dx/length; map->forwardY=dy/length;
    map->pixelsPerMetre=1000.0/scale;
    for (int i=0;i<count;++i)
    {
        dx=(guide[i].x-map->originX)/map->pixelsPerMetre;
        dy=(guide[i].y-map->originY)/map->pixelsPerMetre;
        guide[i].x=dx*map->forwardX+dy*map->forwardY;
        guide[i].y=dy*map->forwardX-dx*map->forwardY;
    }
    double start=0,next=0;
    int used=0;
    for (int i=0;i<count;++i)
    {
        Point a=guide[i], b=guide[(i+1)%count];
        dx=b.x-a.x; dy=b.y-a.y; length=hypot(dx,dy);
        if (length==0) continue;
        while (next<start+length)
        {
            if ((size_t)used>=capacity-77) return 0;
            double f=(next-start)/length;
            out[used++]=(Point){a.x+dx*f,a.y+dy*f};
            next=used*step;
        }
        start+=length;
    }
    if (used<80) return 0;
    *finish=used;
    /* Continue beyond the scoring gate just as the physical print does. */
    memcpy(out+used,out,76*sizeof(*out));
    *size=used+76;
    return 1;
}

int Printed_Load(PrintedTrack *map,const char *name,double scale,double spotDiameterMm,
                 double coverage,double step,Point *path,size_t capacity,int *size,int *finish)
{
    FILE *f=fopen(name,"rb");
    if (!f) { perror(name); return 0; }
    char line[160], magic[20], extra;
    int count=0, ok=0;
    Point *guide=NULL;
    if (!fgets(line,sizeof(line),f) || sscanf(line,"%19s %d %d %d %c",magic,&map->width,&map->height,&count,&extra)!=4
        || strcmp(magic,"PRINTTRACK1") || map->width<32 || map->width>8192 ||
        map->height<32 || map->height>8192 || count<80 || count>100000 || scale<=0) goto done;
    guide=malloc((size_t)count*sizeof(*guide));
    if (!guide) goto done;
    for (int i=0;i<count;++i)
        if (!fgets(line,sizeof(line),f) || sscanf(line,"%lf %lf %c",&guide[i].x,&guide[i].y,&extra)!=2 ||
            !isfinite(guide[i].x) || !isfinite(guide[i].y) || guide[i].x<0 || guide[i].x>=map->width ||
            guide[i].y<0 || guide[i].y>=map->height) goto done;
    map->stride=(map->width+7)/8;
    size_t bytes=(size_t)map->stride*map->height;
    map->white=malloc(bytes);
    if (!map->white || fread(map->white,1,bytes,f)!=bytes || fgetc(f)!=EOF || ferror(f)) goto done;
    map->spotRadiusM=.0005*spotDiameterMm;
    map->coverage=coverage;
    ok=scorePath(map,guide,count,scale,step,path,capacity,size,finish);
done:
    free(guide);
    fclose(f);
    if (!ok) { fprintf(stderr,"Invalid printed course: %s\n",name); Printed_Free(map); }
    return ok;
}

static unsigned isWhite(const PrintedTrack *map,double x,double y)
{
    int col=(int)floor(x), row=(int)floor(y);
    return col>=0 && col<map->width && row>=0 && row<map->height &&
           (map->white[row*map->stride+(col>>3)] & (1u<<(col&7)))!=0;
}

uint16_t Printed_Row(const PrintedTrack *map,double x,double y,double angle,double lead,double pitch)
{
    static const double dx[8]={1,.70710678,0,-.70710678,-1,-.70710678,0,.70710678};
    static const double dy[8]={0,.70710678,1,.70710678,0,-.70710678,-1,-.70710678};
    double c=cos(angle), s=sin(angle), px=x+c*lead, py=y+s*lead;
    double rowX=map->originX+(map->forwardX*px-map->forwardY*py)*map->pixelsPerMetre;
    double rowY=map->originY+(map->forwardY*px+map->forwardX*py)*map->pixelsPerMetre;
    double ax=(-map->forwardX*s-map->forwardY*c)*pitch*map->pixelsPerMetre;
    double ay=(-map->forwardY*s+map->forwardX*c)*pitch*map->pixelsPerMetre;
    double radius=map->spotRadiusM*map->pixelsPerMetre;
    uint16_t bits=0;
    for (unsigned i=0;i<GRAY_CHANNELS;++i)
    {
        double k=i-(GRAY_CHANNELS-1)*.5, cx=rowX+k*ax, cy=rowY+k*ay;
        unsigned white=isWhite(map,cx,cy);
        if (radius>0)
        {
            white*=2;
            for (unsigned j=0;j<8;++j)
                white+=isWhite(map,cx+radius*dx[j],cy+radius*dy[j]);
            white=white>=10*map->coverage;
        }
        if (white) bits|=(uint16_t)(1u<<i);
    }
    return bits;
}
