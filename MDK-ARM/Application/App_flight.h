#ifndef __APP_FLIGHT_H__
#define __APP_FLIGHT_H__

#include "MPU6050.h"
#include "math.h"
#include "Com_filter.h"
#include "Com_debug.h"
#include "Com_IMU.h"
#include "Com_PID.h"
#include "motor.h"
#include "VL53L1X.h"

void App_flight_init(void);

void App_flight_get_euler_angle(void);

void App_flight_pid_process(void);

void App_flight_control_motor(void);

void App_fix_height_pid_process(void);

#endif
