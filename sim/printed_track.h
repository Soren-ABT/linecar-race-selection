#ifndef PRINTED_TRACK_H
#define PRINTED_TRACK_H

#include <stdint.h>
#include <stddef.h>

typedef struct { double x, y; } Point;
typedef struct {
    uint8_t *white;
    int width, height, stride;
    double originX, originY, forwardX, forwardY, pixelsPerMetre;
    double spotRadiusM, coverage;
} PrintedTrack;

/* Optical samples use only the rendered floor. The ordered centreline is
 * transformed and returned separately for the independent lap referee. */
int Printed_Load(PrintedTrack *track, const char *name, double scale, double spotDiameterMm,
                 double coverage, double step, Point *path, size_t capacity, int *size, int *finish);
uint16_t Printed_Row(const PrintedTrack *track,double x,double y,double angle,double lead,double pitch);
void Printed_Free(PrintedTrack *track);

#endif
