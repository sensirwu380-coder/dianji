#ifndef __LINE_TRACE_H
#define __LINE_TRACE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define LINE_TRACE_SENSOR_COUNT 8U

typedef struct
{
  uint8_t active_mask;
  uint8_t active_count;
  int16_t error;
} LineTraceResult_t;

void LineTrace_Init(void);
LineTraceResult_t LineTrace_Read(void);

#ifdef __cplusplus
}
#endif

#endif
