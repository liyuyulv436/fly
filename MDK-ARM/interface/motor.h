#ifndef __MOTOR_H
#define __MOTOR_H

#include "tim.h"

typedef struct {
    TIM_HandleTypeDef *tim;
    uint16_t channel;
    int16_t speed;
    
} Motor_Struct;

void motor_set_speed(Motor_Struct *motor);

void motor_start(Motor_Struct *motor);

#endif
