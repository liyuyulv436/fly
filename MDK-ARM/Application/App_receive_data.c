#include "App_receive_data.h"

extern Remote_Data remote_data; 

uint8_t rx_buff[TX_PLOAD_WIDTH] = {0};

extern Remote_State remote_state;

extern Flight_State flight_state;

Thr_state thr_state = FREE;
//MAX状态进入时间
uint32_t max_enter_time = 0;
//MIn状态进入时间
uint32_t min_enter_time = 0;

uint8_t retry_count = 0;

extern uint16_t fix_height;
extern uint8_t back_buff[TX_PLOAD_WIDTH];

uint8_t App_receive_data(void)
{
    memset(&rx_buff, 0, TX_PLOAD_WIDTH);
    uint8_t res = Int_SI24R1_RxPacket(rx_buff);
    if(res == 0)
    {
        //收到数据准备回传
        Int_SI24R1_TX_Mode();
        uint8_t count = 500;
        while(Int_SI24R1_TxPacket(back_buff) == 1 && count --)
        {
        }
        Int_SI24R1_RX_Mode();
    }
    
    if(strlen((char*)rx_buff) == 0)
    {
        return 1; //没有接收到数据
    }
    if(rx_buff[0] != FRAME_HEAD_CHECK_1 || rx_buff[1] != FRAME_HEAD_CHECK_2 || rx_buff[2] != FRAME_HEAD_CHECK_3)
    {
        return 1; //数据帧头错误
    }
    uint32_t sum =0;
    uint32_t sum_receive = 0;
    
    for(int i = 0; i < 13; i++)
    {
        sum += rx_buff[i];
    }

    sum_receive = rx_buff[13] << 24 | rx_buff[14] << 16 | rx_buff[15] << 8 | rx_buff[16];

    if(sum != sum_receive)
    {
        return 1; //数据校验错误
    }
    remote_data.thr = (rx_buff[3] << 8) | rx_buff[4];
    remote_data.yaw = (rx_buff[5] << 8) | rx_buff[6];
    remote_data.pit = (rx_buff[7] << 8) | rx_buff[8];
    remote_data.rol = (rx_buff[9] << 8) | rx_buff[10];
    remote_data.shutdown = rx_buff[11];
    remote_data.fix_height = rx_buff[12];

   return 0; //数据接收成功
}

void App_process_connect_state(uint8_t res)
{
    if(res == 0)
    {
        remote_state = REMOTE_CONNECTED;
        retry_count = 0;
    }
    else if(res == 1)
    {
        retry_count++;
        if(retry_count >= MAX_RETRY_TIMES)
        {
            remote_state = REMOTE_DISCONNECTED;
        }
    }
    
}

//成功返回0，失败返回1
static uint8_t App_process_unlock(void)
{
 switch(thr_state)
 {
    case FREE:
        if(remote_data.thr >= 900)
        {
            thr_state = MAX;
            max_enter_time = xTaskGetTickCount(); //记录进入MAX状态的时间
        }
        break;
    case MAX:
        if(remote_data.thr < 900)
        {
            if(xTaskGetTickCount() - max_enter_time >= 1000) //保持在MAX状态1秒以上
            {
                thr_state = LEAVE_MAX;
            }
            else
            {
                thr_state = FREE; //未保持1秒，返回FREE状态
            }
        }
        break;
    case LEAVE_MAX:
        if(remote_data.thr <= 100)
        {
            thr_state = MIN;
            min_enter_time = xTaskGetTickCount(); //记录进入MIN状态的时间
        }
        break;
    case MIN:
        if(xTaskGetTickCount() - min_enter_time < 1000)
        {
            if(remote_data.thr > 100)
            {
                thr_state = FREE; //未保持在MIN状态1秒，返回FREE状态
            }
        }
        else
        {
            thr_state = UNLOCK; //保持1秒，返回UNLOCK状态
        }
        break;
    case UNLOCK:
        break;
    default:
        break;

 }
     if(thr_state == UNLOCK)
     {
        return 0; //解锁成功
     }
     return 1; //解锁失败

}

void App_process_flight_state(void)
{
    //使用状态机逻辑实现
    //1轮询调用判断状态   
    switch(flight_state)
    {
        case IDLE:
            if(App_process_unlock() == 0)
            {
                flight_state = NORMAL;
                thr_state = FREE; //解锁成功，重置油门状态
            }
            break;
        case NORMAL:
            if(remote_data.fix_height == 1)
            {
                flight_state = FIX_HEIGHT;
                remote_data.fix_height = 0; //清除标志位

                fix_height = VL53L1X_Getdistance();
            }
            if(remote_state == REMOTE_DISCONNECTED)
            {
                flight_state = FALL;
            }
            break;
        case FIX_HEIGHT:
            if(remote_data.fix_height == 1)
            {
                flight_state = NORMAL;
                remote_data.fix_height = 0; //清除标志位
            }
            if(remote_state == REMOTE_DISCONNECTED)
            {
                flight_state = FALL;
            }
            break;
        case FALL:
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            flight_state = IDLE;
            break;
        default:
            break;
    }
}
