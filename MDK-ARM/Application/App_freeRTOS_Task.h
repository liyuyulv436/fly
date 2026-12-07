#ifndef __APP_FREERTOS_TASK_H__
#define __APP_FREERTOS_TASK_H__

#include "FreeRTOS.h"
#include "task.h"
#include "Com_debug.h"
#include "IP5305.h"
#include "motor.h"
#include "led.h"
#include "Com_config.h"
#include "Int_SI24R1.h"
#include "App_receive_data.h"
#include "App_flight.h"
#include "bat_ADC.h"

void APP_freeRTOS_start(void);

#endif
