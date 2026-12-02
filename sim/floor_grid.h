#ifndef LINECAR_SIM_FLOOR_GRID_H
#define LINECAR_SIM_FLOOR_GRID_H
#include <stdint.h>
#include "printed_track.h"

void Floor_Build(const Point *path,int size,double spacing,int addMarks);
uint16_t Floor_Row(double x,double y,double heading,double pitch,double width);
#endif
