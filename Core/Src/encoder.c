#include "encoder.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

EncoderDevice_t encoder_a =
{
  .htim_encoder = &htim2
};

EncoderDevice_t encoder_b =
{
  .htim_encoder = &htim4
};

void Encoder_InitAll(void)
{
  Encoder_Init(&encoder_a);
  Encoder_Init(&encoder_b);
}

void Encoder_Init(EncoderDevice_t *encoder)
{
  if (HAL_TIM_Encoder_Start(encoder->htim_encoder, TIM_CHANNEL_ALL) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_TIM_SET_COUNTER(encoder->htim_encoder, 0U);
}

int16_t Encoder_GetDeltaAndReset(EncoderDevice_t *encoder)
{
  int16_t encoder_delta;

  encoder_delta = (int16_t)__HAL_TIM_GET_COUNTER(encoder->htim_encoder);
  __HAL_TIM_SET_COUNTER(encoder->htim_encoder, 0U);

  return encoder_delta;
}
