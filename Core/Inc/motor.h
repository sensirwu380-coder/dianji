#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define MOTOR_PWM_COMPARE_MAX 1799U
#define MOTOR_DUTY_MAX        1000U

typedef enum
{
  MOTOR_DIR_STOP = 0,
  MOTOR_DIR_FORWARD,
  MOTOR_DIR_BACKWARD
} MotorDirection_t;

typedef struct
{
  TIM_HandleTypeDef *htim_pwm;
  uint32_t pwm_channel;
  GPIO_TypeDef *dir_in1_port;
  uint16_t dir_in1_pin;
  GPIO_TypeDef *dir_in2_port;
  uint16_t dir_in2_pin;
  uint16_t duty;
  MotorDirection_t direction;
} MotorDevice_t;

extern MotorDevice_t motor_a;
extern MotorDevice_t motor_b;

void Motor_InitAll(void);
void Motor_Init(MotorDevice_t *motor);
void Motor_SetDuty(MotorDevice_t *motor, uint16_t duty);
void Motor_SetDirection(MotorDevice_t *motor, MotorDirection_t direction);
void Motor_SetMotion(MotorDevice_t *motor, MotorDirection_t direction, uint16_t duty);
MotorDirection_t Motor_GetDirection(const MotorDevice_t *motor);
uint16_t Motor_GetDuty(const MotorDevice_t *motor);

#ifdef __cplusplus
}
#endif

#endif
