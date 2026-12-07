#ifndef _MPU6050_H_
#define _MPU6050_H_

#include "i2c.h"
#include "Com_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stdlib.h"

//定义从设备地址
#define MPU6050_ADDR 0x68
//读写地址
#define MPU6050_ADDR_W 0xD0
#define MPU6050_ADDR_R 0xD1

void MPU6050_Init(void);

void MPU6050_Get_Accel(Accel_struct *accel);

void MPU6050_Get_Gyro(Gyro_struct *gyro);

void MPU6050_Get_Data(Gyro_Acc_Struct *data);

#endif
