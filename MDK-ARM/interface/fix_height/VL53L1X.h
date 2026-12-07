#ifndef VL53L1X_H
#define VL53L1X_H

#include "vl53l1_platform.h"
#include "VL53L1X_api.h"
#include "VL53L1X_calibration.h"
#include "FreeRTOS.h"
#include "task.h"


void VL53L1X_Init(void);
uint16_t VL53L1X_Getdistance(void);


#endif
