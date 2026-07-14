#ifndef __UART_VOFA_H
#define __UART_VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void UART_VOFA_Init(void);
void UART_SendByte(uint8_t data);
void UART_SendBuffer(const uint8_t *buffer, uint16_t length);
void UART_SendString(const char *str);
void UART_SendUint8(uint8_t value);
void VOFA_SendFireWaterUint8(uint8_t value);
void VOFA_SendFireWaterFrame(int16_t encoder_value, int8_t direction_value, uint16_t duty_value);
void VOFA_SendDualMotorFrame(int16_t encoder_a_value, int8_t direction_a_value, uint16_t duty_a_value,
                             int16_t encoder_b_value, int8_t direction_b_value, uint16_t duty_b_value);
void VOFA_SendDualMotorSpeedFrame(int16_t target_a_value, int16_t actual_a_value, uint16_t duty_a_value,
                                  int16_t target_b_value, int16_t actual_b_value, uint16_t duty_b_value);

#ifdef __cplusplus
}
#endif

#endif
