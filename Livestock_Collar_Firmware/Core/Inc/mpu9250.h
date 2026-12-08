#ifndef __MPU9250_H
#define __MPU9250_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define INT_PIN_CFG     0x37
#define USER_CTRL       0x6A

/******************** I2C ADDRESS ********************/

#define MPU9250_ADDR       (0x68 << 1)

/******************** REGISTERS ********************/

#define WHO_AM_I           0x75
#define PWR_MGMT_1         0x6B
#define CONFIG             0x1A
#define GYRO_CONFIG        0x1B
#define ACCEL_CONFIG       0x1C
#define ACCEL_CONFIG2      0x1D
#define SMPLRT_DIV         0x19
#define INT_PIN_CFG        0x37

#define ACCEL_XOUT_H       0x3B

/******************** SCALE FACTORS ********************/

#define ACCEL_SCALE_16G    2048.0f
#define GYRO_SCALE_2000    16.4f

/******************** STRUCTURES ********************/

typedef struct
{
    int16_t RawAccelX;
    int16_t RawAccelY;
    int16_t RawAccelZ;

    int16_t RawGyroX;
    int16_t RawGyroY;
    int16_t RawGyroZ;

    float Ax;
    float Ay;
    float Az;

    float Gx;
    float Gy;
    float Gz;

}MPU9250_t;

/******************** FUNCTIONS ********************/

HAL_StatusTypeDef MPU9250_Init(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef MPU9250_Read(MPU9250_t *imu,
                               I2C_HandleTypeDef *hi2c);

#endif
