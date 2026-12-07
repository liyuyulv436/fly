#ifndef __COM_CONFIG_H__
#define __COM_CONFIG_H__

#include "main.h"

typedef enum
{
    REMOTE_CONNECTED = 0,
    REMOTE_DISCONNECTED,

}Remote_State;

//飞行状态
typedef enum
{
    IDLE = 0,
    NORMAL,
    FIX_HEIGHT,
    FALL,
}Flight_State;

typedef struct
{
    int16_t thr;
    int16_t yaw;
    int16_t rol;
    int16_t pit;
    uint8_t shutdown;
    uint8_t fix_height;
}Remote_Data;

//油门解锁状态
typedef enum
{
    FREE = 0,
    MAX,
    LEAVE_MAX,
    MIN,
    UNLOCK,
}Thr_state;

//陀螺仪数据结构体
typedef struct
{
    int16_t gyro_x;//向右飞为正
    int16_t gyro_y;//向前飞为正
    int16_t gyro_z;//逆时针旋转为正
}Gyro_struct;

typedef struct
{
    int16_t acc_x;//往前飞为正
    int16_t acc_y;//往左飞为正
    int16_t acc_z;//向上飞为正
}Accel_struct;

typedef struct
{
    Gyro_struct gyro;
    Accel_struct acc;
}Gyro_Acc_Struct;

//解算得来的欧拉角
typedef struct
{
    float yaw;
    float pitch;
    float roll;   
}Euler_struct;

#endif
