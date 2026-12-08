#include "mpu9250.h"
#define GRAVITY 9.80665f

static uint8_t data[14];

HAL_StatusTypeDef MPU9250_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t cfg;

    /* Wake Up */

    cfg = 0x00;

    if(HAL_I2C_Mem_Write(hi2c,
                         MPU9250_ADDR,
                         PWR_MGMT_1,
                         1,
                         &cfg,
                         1,
                         100)!=HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(100);

    /* Accelerometer ±16g */

    cfg = 0x18;

    HAL_I2C_Mem_Write(hi2c,
                      MPU9250_ADDR,
                      ACCEL_CONFIG,
                      1,
                      &cfg,
                      1,
                      100);

    /* Gyroscope ±2000dps */

    cfg = 0x18;

    HAL_I2C_Mem_Write(hi2c,
                      MPU9250_ADDR,
                      GYRO_CONFIG,
                      1,
                      &cfg,
                      1,
                      100);

    /* Low Pass Filter */

    cfg = 0x03;

    HAL_I2C_Mem_Write(hi2c,
                      MPU9250_ADDR,
                      CONFIG,
                      1,
                      &cfg,
                      1,
                      100);

    /* Sample Rate */

    cfg = 99;

    HAL_I2C_Mem_Write(hi2c,
                      MPU9250_ADDR,
                      SMPLRT_DIV,
                      1,
                      &cfg,
                      1,
                      100);

    /* Disable MPU I2C Master */

    cfg = 0x00;

    HAL_I2C_Mem_Write(hi2c,
                      MPU9250_ADDR,
                      USER_CTRL,
                      1,
                      &cfg,
                      1,
                      100);

    /* Enable I2C Bypass */

    cfg = 0x02;

    HAL_I2C_Mem_Write(hi2c,
                      MPU9250_ADDR,
                      INT_PIN_CFG,
                      1,
                      &cfg,
                      1,
                      100);

    HAL_Delay(20);

    return HAL_OK;
}

HAL_StatusTypeDef MPU9250_Read(MPU9250_t *imu,
                               I2C_HandleTypeDef *hi2c)
{
    if(HAL_I2C_Mem_Read(hi2c,
                        MPU9250_ADDR,
                        ACCEL_XOUT_H,
                        1,
                        data,
                        14,
                        100)!=HAL_OK)
    {
        return HAL_ERROR;
    }

    imu->RawAccelX=(data[0]<<8)|data[1];
    imu->RawAccelY=(data[2]<<8)|data[3];
    imu->RawAccelZ=(data[4]<<8)|data[5];

    imu->RawGyroX=(data[8]<<8)|data[9];
    imu->RawGyroY=(data[10]<<8)|data[11];
    imu->RawGyroZ=(data[12]<<8)|data[13];

    imu->Ax = ((float)imu->RawAccelX / ACCEL_SCALE_16G) * GRAVITY;
    imu->Ay = ((float)imu->RawAccelY / ACCEL_SCALE_16G) * GRAVITY;
    imu->Az = ((float)imu->RawAccelZ / ACCEL_SCALE_16G) * GRAVITY;

    imu->Gx=(float)imu->RawGyroX/GYRO_SCALE_2000;
    imu->Gy=(float)imu->RawGyroY/GYRO_SCALE_2000;
    imu->Gz=(float)imu->RawGyroZ/GYRO_SCALE_2000;



    return HAL_OK;
}
