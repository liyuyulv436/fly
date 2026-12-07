#include "App_flight.h"

Gyro_Acc_Struct gyro_acc_data = {0};
Euler_struct euler_angle = {0};
Gyro_struct last_gyro_data = {0};
float gyro_z_sum = 0;

extern Remote_Data remote_data;
extern Flight_State flight_state;
extern TaskHandle_t com_task_Handle;

//俯仰角PID结构体
PID_Struct pitch_pid = {.kp = 7.0, .ki = 0.000001, .kd = 0.000001};
//Y轴角速度结构体（俯仰角内环）
PID_Struct gyro_y_pid = {.kp = 2.0, .ki = 0.01, .kd = 0.08};

PID_Struct roll_pid = {.kp = 7.0, .ki = 0.000001, .kd = 0.000001};
PID_Struct gyro_x_pid = {.kp = 2.0, .ki = 0.01, .kd = 0.08};

PID_Struct yaw_pid = {.kp = 4.0, .ki = 0.000001, .kd = 0.000001};
PID_Struct gyro_z_pid = {.kp = 6.0, .ki = 0.05, .kd = 0.5};

Motor_Struct left_top_motor = {&htim3, TIM_CHANNEL_1, 0};
Motor_Struct right_top_motor = {&htim2, TIM_CHANNEL_2, 0};
Motor_Struct left_bottom_motor = {&htim4, TIM_CHANNEL_4, 0};
Motor_Struct right_bottom_motor = {&htim1, TIM_CHANNEL_3, 0};

extern uint16_t  fix_height;

//定高结构体
PID_Struct fix_height_pid = {.kp = -0.5, .ki = 0.000001, .kd = -0.20};

void App_flight_get_euler_angle(void)
{
    MPU6050_Get_Data(&gyro_acc_data);
    
    gyro_acc_data.gyro.gyro_x = Common_Filter_LowPass(gyro_acc_data.gyro.gyro_x, last_gyro_data.gyro_x);
    gyro_acc_data.gyro.gyro_y = Common_Filter_LowPass(gyro_acc_data.gyro.gyro_y, last_gyro_data.gyro_y);
	gyro_acc_data.gyro.gyro_z = Common_Filter_LowPass(gyro_acc_data.gyro.gyro_z, last_gyro_data.gyro_z);
	
    last_gyro_data.gyro_x = gyro_acc_data.gyro.gyro_x;
	last_gyro_data.gyro_y = gyro_acc_data.gyro.gyro_y;
	last_gyro_data.gyro_z = gyro_acc_data.gyro.gyro_z;

    gyro_acc_data.acc.acc_x = Common_Filter_KalmanFilter(&kfs[0], gyro_acc_data.acc.acc_x);
	gyro_acc_data.acc.acc_y = Common_Filter_KalmanFilter(&kfs[1], gyro_acc_data.acc.acc_y);
	gyro_acc_data.acc.acc_z = Common_Filter_KalmanFilter(&kfs[2], gyro_acc_data.acc.acc_z);

    //姿态解算
    //euler_angle.pitch = atan2(gyro_acc_data.acc.acc_x, gyro_acc_data.acc.acc_z) / 3.14159 * 180;
	//euler_angle.roll = atan2(gyro_acc_data.acc.acc_y, gyro_acc_data.acc.acc_z) / 3.14159 * 180;
	//偏航角只能用角速度积分
    //gyro_z_sum += (gyro_acc_data.gyro.gyro_z * 2000.0 / 32768.0 )* 0.006;
    //euler_angle.yaw = gyro_z_sum;

    //用四元数姿态解算
    Com_IMU_GetEulerAngle(&gyro_acc_data, &euler_angle, 0.006);

}

void App_flight_pid_process(void)
{
    //倾角在+-10度
	pitch_pid.desire = (remote_data.pit - 500) / 50.0;
    pitch_pid.measure = euler_angle.pitch;
    //单位要保持一致 
    gyro_y_pid.measure =(gyro_acc_data.gyro.gyro_y * 2000.0 / 32768.0);
    Com_PID_Calc_Chain(&pitch_pid, &gyro_y_pid);


    roll_pid.desire = (remote_data.rol - 500) / 50.0;
    roll_pid.measure = euler_angle.roll;
    gyro_x_pid.measure =(gyro_acc_data.gyro.gyro_x * 2000.0 / 32768.0);
    Com_PID_Calc_Chain(&roll_pid, &gyro_x_pid);


    yaw_pid.desire = (remote_data.yaw - 500);
    yaw_pid.measure = euler_angle.yaw;
	gyro_z_pid.measure =(gyro_acc_data.gyro.gyro_z * 2000.0 / 32768.0);
	Com_PID_Calc_Chain(&yaw_pid, &gyro_z_pid);

}

void App_flight_control_motor(void)
{
    switch(flight_state)
    {
        case IDLE:
            left_top_motor.speed = 0;
			right_top_motor.speed = 0;
			left_bottom_motor.speed = 0;
			right_bottom_motor.speed = 0;
            break;
        case NORMAL:
           //俯仰角，向前飞有角速度，正误差，需要一个向后飞的反馈，前俩转的快
            left_top_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output + Com_limit(gyro_z_pid.output, 100, -100);
			right_top_motor.speed =  remote_data.thr + gyro_y_pid.output + gyro_x_pid.output - Com_limit(gyro_z_pid.output, 100, -100);
			left_bottom_motor.speed = remote_data.thr - gyro_y_pid.output - gyro_x_pid.output - Com_limit(gyro_z_pid.output, 100, -100);
			right_bottom_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output + Com_limit(gyro_z_pid.output, 100, -100);
            break;
        case FIX_HEIGHT:
            left_top_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output + Com_limit(gyro_z_pid.output, 100, -100) + fix_height_pid.output;
			right_top_motor.speed =  remote_data.thr + gyro_y_pid.output + gyro_x_pid.output - Com_limit(gyro_z_pid.output, 100, -100) + fix_height_pid.output;
			left_bottom_motor.speed = remote_data.thr - gyro_y_pid.output - gyro_x_pid.output - Com_limit(gyro_z_pid.output, 100, -100) + fix_height_pid.output;
			right_bottom_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output + Com_limit(gyro_z_pid.output, 100, -100) + fix_height_pid.output;
            break;
        case FALL:
            //一直处理到满足条件 修改状态到IDLE,每6ms速度减少3
            left_top_motor.speed -= 3;
			right_top_motor.speed -= 3;
			left_bottom_motor.speed -= 3;
			right_bottom_motor.speed -= 3;
            if(left_top_motor.speed <= 0 && right_top_motor.speed <= 0 && left_bottom_motor.speed <= 0 && right_bottom_motor.speed <= 0)
            {
                //故障处理完成
                xTaskNotifyGive(com_task_Handle);
            }
            break;
        default:
            break;
    }	

    left_top_motor.speed =  Com_limit(left_top_motor.speed, 700, 0);
    right_top_motor.speed =  Com_limit(right_top_motor.speed, 700, 0);
	left_bottom_motor.speed =  Com_limit(left_bottom_motor.speed, 700, 0);
	right_bottom_motor.speed =  Com_limit(right_bottom_motor.speed, 700, 0);

    //安全限制
    if(remote_data.thr < 50)
    {
		left_top_motor.speed = 0;
		right_top_motor.speed = 0;
		left_bottom_motor.speed = 0;
		right_bottom_motor.speed = 0;
    }

    motor_set_speed(&left_top_motor);
	motor_set_speed(&right_top_motor);
	motor_set_speed(&left_bottom_motor);
	motor_set_speed(&right_bottom_motor);
}

void App_flight_init(void)
{
    MPU6050_Init();
    
    motor_start(&left_top_motor);
    motor_start(&right_top_motor);
	motor_start(&left_bottom_motor);
	motor_start(&right_bottom_motor);

    VL53L1X_Init();
}

void App_fix_height_pid_process(void)
{
    //目标值为进入定高时的高度
    fix_height_pid.desire = fix_height;
	fix_height_pid.measure = VL53L1X_Getdistance();
	Com_PID_Calc(&fix_height_pid);
}

