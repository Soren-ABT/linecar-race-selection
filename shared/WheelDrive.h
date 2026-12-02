#ifndef LINE_CAR_WHEEL_DRIVE_H
#define LINE_CAR_WHEEL_DRIVE_H

#include <stdint.h>
#include "CarConfig.h"

void WheelDrive_Init(uint32_t TimerClockHz);
void WheelDrive_SetDuty(Wheel_t Wheel, uint16_t Permille);

#endif
