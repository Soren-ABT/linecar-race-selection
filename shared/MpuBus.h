#ifndef LINE_CAR_MPU_BUS_H
#define LINE_CAR_MPU_BUS_H

#include <stdint.h>

void MpuBus_Init(void);
uint8_t MpuBus_Read(uint8_t Address, uint8_t Register, uint8_t *Data, uint8_t Length);
uint8_t MpuBus_Write(uint8_t Address, uint8_t Register, uint8_t Value);

#endif
