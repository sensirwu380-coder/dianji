#ifndef __SPEED_PI_H
#define __SPEED_PI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef struct
{
  float kp;
  float ki;
  float last_error;
  float output;
  float output_min;
  float output_max;
} SpeedPIController_t;

void SpeedPI_Init(SpeedPIController_t *controller, float kp, float ki, float correction_limit);
int16_t SpeedPI_Update(SpeedPIController_t *controller, int16_t target_speed, int16_t actual_speed);
void SpeedPI_Reset(SpeedPIController_t *controller);

#ifdef __cplusplus
}
#endif

#endif
