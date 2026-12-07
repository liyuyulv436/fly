#include "mpu6050.h"

int32_t acc_x_offset = 0;
int32_t acc_y_offset = 0;
int32_t acc_z_offset = 0;
int32_t gyro_x_offset = 0;
int32_t gyro_y_offset = 0;
int32_t gyro_z_offset = 0;

//写寄存器
void MPU6050_Write_Reg(uint8_t reg, uint8_t data)
{
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR_W, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
}

//读寄存器
uint8_t MPU6050_Read_Reg(uint8_t reg, uint8_t *data)
{
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR_R, reg, I2C_MEMADD_SIZE_8BIT, data, 1, 1000);
    return 0;
}

void MPU6050_calculate_offset(void)
{
    //等待飞机平放放稳：前后俩次加速度差值小于200，连续100次
    Accel_struct data_current = {0};
    Accel_struct data_last = {0};
    uint8_t count = 0;
    MPU6050_Get_Accel(&data_last);
    while(count < 100)
    {
        MPU6050_Get_Accel(&data_current);
        if(abs(data_current.acc_x - data_last.acc_x) < 400 && abs(data_current.acc_y - data_last.acc_y) < 400 && abs(data_current.acc_z - data_last.acc_z) < 400)
        {
            count++;
        }
        else
        {
            count = 0;
        }
        data_last = data_current;
        vTaskDelay(6);
    }
    
    Gyro_Acc_Struct data = {0};
    int32_t acc_x_sum = 0;
    int32_t acc_y_sum = 0;
	int32_t acc_z_sum = 0;
	int32_t gyro_x_sum = 0;
	int32_t gyro_y_sum = 0;
	int32_t gyro_z_sum = 0;

    for(uint8_t i = 0; i < 100; i++)
    {
        MPU6050_Get_Data(&data);
        acc_x_sum += (data.acc.acc_x - 0);
		acc_y_sum += (data.acc.acc_y - 0);
		acc_z_sum += (data.acc.acc_z - 16384);
		gyro_x_sum += (data.gyro.gyro_x - 0);
		gyro_y_sum += (data.gyro.gyro_y - 0);
		gyro_z_sum += (data.gyro.gyro_z - 0);
        vTaskDelay(6);
    }

    acc_x_offset = acc_x_sum / 100;
	acc_y_offset = acc_y_sum / 100;
	acc_z_offset = acc_z_sum / 100;
	gyro_x_offset = gyro_x_sum / 100;
	gyro_y_offset = gyro_y_sum / 100;
	gyro_z_offset = gyro_z_sum / 100;
}

void MPU6050_Init(void)
{
    MPU6050_Write_Reg(0x6B, 0x80); //唤醒MPU6050
    uint8_t data = 0;
    while(data != 0x40)
    {
        MPU6050_Read_Reg(0x6B, &data); //读取WHO_AM_I寄存器，检查是否唤醒成功
    }
    MPU6050_Write_Reg(0x6B, 0x00); //进入到正常工作状态
    //角速度
    MPU6050_Write_Reg(0x1B, 3 << 3); //±2000°/s
    //加速度
    MPU6050_Write_Reg(0x1C, 0x00); //±2g
    //关闭用不到的
    MPU6050_Write_Reg(0x38, 0x00); 
    MPU6050_Write_Reg(0x6A, 0x00); 
    //设置采样率，采样率必须大于2倍使用频率
    MPU6050_Write_Reg(0x19, 0x01); //采样率500Hz
    //设置低通滤波器，188HZ
    MPU6050_Write_Reg(0x1A, 1);
    //系统时钟添加PLL
    MPU6050_Write_Reg(0x6B, 0x01);
    //使能加速度传感器和陀螺仪传感器
    MPU6050_Write_Reg(0x6C, 0x02);

    MPU6050_calculate_offset();
}

void MPU6050_Get_Accel(Accel_struct *accel)
{
    uint8_t hight = 0, low = 0;
    MPU6050_Read_Reg(0x3B, &hight);
    MPU6050_Read_Reg(0x3C, &low);
    accel->acc_x = ((hight << 8) | low) - acc_x_offset;
    MPU6050_Read_Reg(0x3D, &hight);
    MPU6050_Read_Reg(0x3E, &low);
    accel->acc_y = ((hight << 8) | low) - acc_y_offset;
    MPU6050_Read_Reg(0x3F, &hight);
    MPU6050_Read_Reg(0x40, &low);
    accel->acc_z = ((hight << 8) | low) - acc_z_offset;
}

void MPU6050_Get_Gyro(Gyro_struct *gyro)
{
    uint8_t hight = 0, low = 0;
    MPU6050_Read_Reg(0x43, &hight);
    MPU6050_Read_Reg(0x44, &low);
    gyro->gyro_x = ((hight << 8) | low) - gyro_x_offset;
    MPU6050_Read_Reg(0x45, &hight);
    MPU6050_Read_Reg(0x46, &low);
    gyro->gyro_y = ((hight << 8) | low) - gyro_y_offset;
    MPU6050_Read_Reg(0x47, &hight);
    MPU6050_Read_Reg(0x48, &low);
    gyro->gyro_z = ((hight << 8) | low) - gyro_z_offset;

}

void MPU6050_Get_Data(Gyro_Acc_Struct *data)
{
    MPU6050_Get_Accel(&data->acc);
    MPU6050_Get_Gyro(&data->gyro);
}
