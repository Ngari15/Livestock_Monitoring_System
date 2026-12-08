#ifndef __AK8963_H
#define __AK8963_H

#include "stm32f4xx_hal.h"

#define AK8963_ADDR        (0x0C << 1)

#define AK8963_WIA         0x00
#define AK8963_ST1         0x02
#define AK8963_HXL         0x03
#define AK8963_ST2         0x09

#define AK8963_CNTL1       0x0A
#define AK8963_ASAX        0x10

typedef struct
{
    int16_t RawX;
    int16_t RawY;
    int16_t RawZ;

    float Mx;
    float My;
    float Mz;

    float ASA_X;
    float ASA_Y;
    float ASA_Z;

}AK8963_t;

HAL_StatusTypeDef AK8963_Init(I2C_HandleTypeDef *hi2c,
                              AK8963_t *mag);

HAL_StatusTypeDef AK8963_Read(I2C_HandleTypeDef *hi2c,
                              AK8963_t *mag);

#endif
