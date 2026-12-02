#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdint.h>

void    Serial_Init(void);
void    Serial_SendByte(uint8_t Byte);
void    Serial_SendString(char *String);
void    Serial_SendNumber(int32_t Number);
void    Serial_SendFloat1(float Value);
uint8_t Serial_GetLine(char *Line, uint8_t Size);

#endif
