#include "line_trace.h"

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  int16_t weight;
} LineTraceSensor_t;

static const LineTraceSensor_t line_trace_sensors[LINE_TRACE_SENSOR_COUNT] =
{
  {LINE_SENSOR_X1_GPIO_Port, LINE_SENSOR_X1_Pin, 5},
  {LINE_SENSOR_X2_GPIO_Port, LINE_SENSOR_X2_Pin, 4},
  {LINE_SENSOR_X3_GPIO_Port, LINE_SENSOR_X3_Pin, 2},
  {LINE_SENSOR_X4_GPIO_Port, LINE_SENSOR_X4_Pin, 0},
  {LINE_SENSOR_X5_GPIO_Port, LINE_SENSOR_X5_Pin, 0},
  {LINE_SENSOR_X6_GPIO_Port, LINE_SENSOR_X6_Pin, -2},
  {LINE_SENSOR_X7_GPIO_Port, LINE_SENSOR_X7_Pin, -4},
  {LINE_SENSOR_X8_GPIO_Port, LINE_SENSOR_X8_Pin, -5}
};

void LineTrace_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();

  GPIO_InitStruct.Pin = LINE_SENSOR_X1_Pin | LINE_SENSOR_X2_Pin | LINE_SENSOR_X3_Pin |
                        LINE_SENSOR_X4_Pin | LINE_SENSOR_X5_Pin | LINE_SENSOR_X6_Pin |
                        LINE_SENSOR_X7_Pin | LINE_SENSOR_X8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
}

LineTraceResult_t LineTrace_Read(void)
{
  LineTraceResult_t result = {0U, 0U, 0};
  uint8_t i;

  for (i = 0U; i < LINE_TRACE_SENSOR_COUNT; i++)
  {
    if (HAL_GPIO_ReadPin(line_trace_sensors[i].port, line_trace_sensors[i].pin) == GPIO_PIN_SET)
    {
      result.active_mask |= (uint8_t)(1U << i);
      result.active_count++;
      result.error = (int16_t)(result.error + line_trace_sensors[i].weight);
    }
  }

  return result;
}
