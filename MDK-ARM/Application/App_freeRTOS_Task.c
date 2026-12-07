#include "App_freeRTOS_Task.h"

LED_Struct led1 = {LED1_GPIO_Port, LED1_Pin};
LED_Struct led2 = {LED2_GPIO_Port, LED2_Pin};
LED_Struct led3 = {LED3_GPIO_Port, LED3_Pin};
LED_Struct led4 = {LED4_GPIO_Port, LED4_Pin};

//表示初始遥控状态
Remote_State remote_state = REMOTE_DISCONNECTED;

//表示初始飞行状态
Flight_State flight_state = IDLE;

//按下定高时飞行高度
uint16_t fix_height = 0;

//电池电压
uint8_t back_buff[TX_PLOAD_WIDTH] = {0};

Remote_Data remote_data = {.thr = 0,.yaw = 500, .rol = 500, .pit = 500, .fix_height = 0, .shutdown = 0};

#define POWER_TASK_STACK_SIZE 128
#define POWER_TASK_PRIORITY 4
TaskHandle_t power_task_Handle;
//定义任务的周期
#define POWER_TASK_PERIOD 10000
void power_task(void *args);

//飞行控制任务
#define FLY_TASK_STACK_SIZE 128
#define FLY_TASK_PRIORITY 3
#define FLY_TASK_PERIOD 6
TaskHandle_t fly_task_Handle;
void fly_task(void *args);

//灯控任务
#define LED_TASK_STACK_SIZE 128
#define LED_TASK_PRIORITY 1
#define LED_TASK_PERIOD 100
TaskHandle_t led_task_Handle;
void led_task(void *args);

//通讯任务
#define COM_TASK_STACK_SIZE 128
#define COM_TASK_PRIORITY 4
TaskHandle_t com_task_Handle;
void com_task(void *args);
#define COM_TASK_PERIOD 10

void APP_freeRTOS_start(void)
{
 //创建任务
  xTaskCreate(power_task, "power_task", POWER_TASK_STACK_SIZE, NULL, POWER_TASK_PRIORITY, &power_task_Handle);
  xTaskCreate(fly_task, "fly_task", FLY_TASK_STACK_SIZE, NULL, FLY_TASK_PRIORITY, &fly_task_Handle);
  xTaskCreate(led_task, "led_task", LED_TASK_STACK_SIZE, NULL, LED_TASK_PRIORITY, &led_task_Handle);
  xTaskCreate(com_task, "com_task", COM_TASK_STACK_SIZE, NULL, COM_TASK_PRIORITY, &com_task_Handle);
  //启动调度器
  vTaskStartScheduler();	
}

void power_task(void *args)
{   
  //获取基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
  while(1)
  {
    
    //vTaskDelayUntil(&xLastWakeTime, POWER_TASK_PERIOD);
    //IP5305_start();
    //使用直接任务通知接收方式
     uint32_t res = ulTaskNotifyTake(pdTRUE, POWER_TASK_PERIOD);
    if(res != 0)
    {
      IP5305_stop();
    }
    else
    {
      IP5305_start();
    }

  }
}

void fly_task(void *args)
{
  //获取基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
  App_flight_init();
  uint8_t count = 0;
  while(1)
  {
    //获取三轴加速度角速度
    App_flight_get_euler_angle();

    //PID处理
    App_flight_pid_process();

    //判断定高
    if(flight_state == FIX_HEIGHT)
    {
        count++;
        if(count >= 4)
        {
          App_fix_height_pid_process();
          count = 0;
        }

    }

    //电机控制
    App_flight_control_motor();

    vTaskDelayUntil(&xLastWakeTime, FLY_TASK_PERIOD);
   
  }
}

void led_task(void *args)
{
  //获取基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
  uint8_t count = 0;
  while(1)
  {
     count++;
    //前俩个表示遥控，后俩个表示飞行
    if (remote_state == REMOTE_CONNECTED)
    {
      led_turn_on(&led1);
      led_turn_on(&led2);
    }
    else if( remote_state == REMOTE_DISCONNECTED)
    {
      led_turn_off(&led1);
      led_turn_off(&led2);
    }

    if (flight_state == IDLE)
    {
      //500ms闪烁一次
      if(count % 5 == 0)
      {
        led_toggle(&led3);
        led_toggle(&led4);
       
      }
    }
    else if(flight_state == NORMAL)
    {
      //200ms闪烁一次
     if(count % 2 == 0)
      {
        led_toggle(&led3);
        led_toggle(&led4);
      }
    }
    else if(flight_state == FIX_HEIGHT)
    {
      led_turn_on(&led3);
      led_turn_on(&led4);
    }
    else if(flight_state == FALL)
    {
      led_turn_off(&led3);
      led_turn_off(&led4);
    }
    if(count == 10)
    {
      count = 0;
    }
    vTaskDelayUntil(&xLastWakeTime, LED_TASK_PERIOD);
  }
}

void com_task(void *args)
{
  
  BAT_ADC_Init();
  while(1)
  {
    uint8_t res = App_receive_data();

    App_process_connect_state(res);

    if(remote_data.shutdown == 1)
    {
      //IP5305_stop();可以使用但项目结构奇怪
      //使用freertos的直接任务通知，通知电源任务、
      xTaskNotifyGive(power_task_Handle);
    }
    
  App_process_flight_state();

  float voltage = BAT_ADC_Read();
  sprintf(back_buff, "%.2f", voltage);

    vTaskDelay(COM_TASK_PERIOD);
    
  }
}
