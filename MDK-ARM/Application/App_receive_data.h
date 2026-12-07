#ifndef __APP_RECEIVE_DATA_H__
#define __APP_RECEIVE_DATA_H__

#include "Int_SI24R1.h"
#include "Com_config.h"
#include "VL53L1X.h"

#define FRAME_HEAD_CHECK_1 'w'
#define FRAME_HEAD_CHECK_2 'r'
#define FRAME_HEAD_CHECK_3 'j'

//最大重试次数
#define MAX_RETRY_TIMES 5

uint8_t App_receive_data(void);

void App_process_connect_state(uint8_t res);

void App_process_flight_state(void);

#endif 
