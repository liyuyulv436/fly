#include "motor.h"

void motor_set_speed(Motor_Struct *motor)
{
   __HAL_TIM_SET_COMPARE(motor->tim, motor->channel, motor->speed);

}

void motor_start(Motor_Struct *motor)
{
    HAL_TIM_PWM_Start(motor->tim, motor->channel);
}
