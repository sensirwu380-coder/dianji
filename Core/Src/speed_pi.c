#include "speed_pi.h"
#include "motor.h"

static float SpeedPI_ClampFloat(float value, float min_value, float max_value)
{
  if (value > max_value)
  {
    return max_value;
  }

  if (value < min_value)
  {
    return min_value;
  }

  return value;
}

void SpeedPI_Init(SpeedPIController_t *controller, float kp, float ki, float correction_limit)
{
  controller->kp = kp;
  controller->ki = ki;
  controller->last_error = 0.0f;
  controller->output = 0.0f;
  controller->output_min = -correction_limit;
  controller->output_max = correction_limit;
}

int16_t SpeedPI_Update(SpeedPIController_t *controller, int16_t target_speed, int16_t actual_speed)
{
  float error = (float)(target_speed - actual_speed);
  float delta_output;

  delta_output = controller->kp * (error - controller->last_error) +
                 controller->ki * error;
  controller->output = SpeedPI_ClampFloat(controller->output + delta_output,
                                          controller->output_min,
                                          controller->output_max);
  controller->last_error = error;

  if (controller->output >= 0.0f)
  {
    return (int16_t)(controller->output + 0.5f);
  }

  return (int16_t)(controller->output - 0.5f);
}

void SpeedPI_Reset(SpeedPIController_t *controller)
{
  controller->last_error = 0.0f;
  controller->output = 0.0f;
}
