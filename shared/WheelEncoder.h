#ifndef LINE_CAR_WHEEL_ENCODER_H
#define LINE_CAR_WHEEL_ENCODER_H

#include <stdint.h>
#include "CarConfig.h"

void WheelEncoder_Init(void);
int32_t WheelEncoder_Count(Wheel_t Wheel);
float WheelEncoder_Rpm(Wheel_t Wheel, int32_t Delta);

#endif
