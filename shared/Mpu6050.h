#ifndef LINE_CAR_MPU6050_H
#define LINE_CAR_MPU6050_H

#include <stdint.h>

typedef enum { MPU_OFF, MPU_SEARCH, MPU_WARMUP, MPU_CALIBRATING, MPU_READY } MpuState_t;

void Mpu6050_Enable(uint8_t Enable, uint32_t Tick);
/* Foreground only; stationary means no drive command or encoder movement. */
void Mpu6050_Service(uint32_t Tick, uint8_t Stationary);
MpuState_t Mpu6050_State(void);
/* Rightward yaw is positive. Safe to sample from the control interrupt. */
uint8_t Mpu6050_Yaw(uint32_t Tick, float *RightDps);

#endif
