#include "motor.h"

extern TIM_HandleTypeDef htim3;

MotorDevice_t motor_a =
{
  .htim_pwm = &htim3,
  .pwm_channel = TIM_CHANNEL_1,
  .dir_in1_port = MOTOR_A_DIR_IN1_GPIO_Port,
  .dir_in1_pin = MOTOR_A_DIR_IN1_Pin,
  .dir_in2_port = MOTOR_A_DIR_IN2_GPIO_Port,
  .dir_in2_pin = MOTOR_A_DIR_IN2_Pin,
  .duty = 0U,
  .direction = MOTOR_DIR_STOP
};

MotorDevice_t motor_b =
{
  .htim_pwm = &htim3,
  .pwm_channel = TIM_CHANNEL_2,
  .dir_in1_port = MOTOR_B_DIR_IN1_GPIO_Port,
  .dir_in1_pin = MOTOR_B_DIR_IN1_Pin,
  .dir_in2_port = MOTOR_B_DIR_IN2_GPIO_Port,
  .dir_in2_pin = MOTOR_B_DIR_IN2_Pin,
  .duty = 0U,
  .direction = MOTOR_DIR_STOP
};

static uint16_t Motor_ClampDuty(uint16_t duty)
{
  if (duty > MOTOR_DUTY_MAX)
  {
    return MOTOR_DUTY_MAX;
  }

  return duty;
}

static uint16_t Motor_DutyToCompare(uint16_t duty)
{
  return (uint16_t)(((uint32_t)duty * MOTOR_PWM_COMPARE_MAX) / MOTOR_DUTY_MAX);
}

void Motor_InitAll(void)
{
  Motor_Init(&motor_a);
  Motor_Init(&motor_b);
}

void Motor_Init(MotorDevice_t *motor)
{
  motor->duty = 0U;
  motor->direction = MOTOR_DIR_STOP;

  if (HAL_TIM_PWM_Start(motor->htim_pwm, motor->pwm_channel) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_TIM_SET_COMPARE(motor->htim_pwm, motor->pwm_channel, 0U);

  HAL_GPIO_WritePin(motor->dir_in1_port, motor->dir_in1_pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(motor->dir_in2_port, motor->dir_in2_pin, GPIO_PIN_RESET);
}

void Motor_SetDuty(MotorDevice_t *motor, uint16_t duty)
{
  motor->duty = Motor_ClampDuty(duty);
  __HAL_TIM_SET_COMPARE(motor->htim_pwm, motor->pwm_channel, Motor_DutyToCompare(motor->duty));
}

void Motor_SetDirection(MotorDevice_t *motor, MotorDirection_t direction)
{
  motor->direction = direction;

  switch (direction)
  {
    case MOTOR_DIR_FORWARD:
      HAL_GPIO_WritePin(motor->dir_in1_port, motor->dir_in1_pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(motor->dir_in2_port, motor->dir_in2_pin, GPIO_PIN_SET);
      break;

    case MOTOR_DIR_BACKWARD:
      HAL_GPIO_WritePin(motor->dir_in1_port, motor->dir_in1_pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(motor->dir_in2_port, motor->dir_in2_pin, GPIO_PIN_RESET);
      break;

    case MOTOR_DIR_STOP:
    default:
      HAL_GPIO_WritePin(motor->dir_in1_port, motor->dir_in1_pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(motor->dir_in2_port, motor->dir_in2_pin, GPIO_PIN_RESET);
      break;
  }
}

void Motor_SetMotion(MotorDevice_t *motor, MotorDirection_t direction, uint16_t duty)
{
  Motor_SetDuty(motor, duty);
  Motor_SetDirection(motor, direction);
}

MotorDirection_t Motor_GetDirection(const MotorDevice_t *motor)
{
  return motor->direction;
}

uint16_t Motor_GetDuty(const MotorDevice_t *motor)
{
  return motor->duty;
}
