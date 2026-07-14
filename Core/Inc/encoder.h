#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef struct
{
  TIM_HandleTypeDef *htim_encoder;
} EncoderDevice_t;

extern EncoderDevice_t encoder_a;
extern EncoderDevice_t encoder_b;

void Encoder_InitAll(void);
void Encoder_Init(EncoderDevice_t *encoder);
int16_t Encoder_GetDeltaAndReset(EncoderDevice_t *encoder);

#ifdef __cplusplus
}
#endif

#endif
