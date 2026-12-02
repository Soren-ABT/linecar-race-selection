#ifndef LINE_CAR_PLATFORM_H
#define LINE_CAR_PLATFORM_H

#if defined(LINECAR_SIM)
#include <stdint.h>
/* The desktop model calls the control tick synchronously. */
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
void Car_SimTick(void);
#elif defined(LINECAR_MSPM0)
#include <ti/driverlib/driverlib.h>
void MspBoard_Init(void);
#else
#include "stm32f10x.h"
#endif

#endif
