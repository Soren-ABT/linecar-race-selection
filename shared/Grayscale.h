#ifndef LINE_CAR_GRAYSCALE_H
#define LINE_CAR_GRAYSCALE_H

#include <stdint.h>

#ifdef LINECAR_10CH_4IN
#define GRAY_CHANNELS 10u
#else
#define GRAY_CHANNELS 12u
#endif

void Grayscale_Init(void);
void Grayscale_Request(void);
uint8_t Grayscale_TakeFrame(uint16_t *Bits);

#endif
