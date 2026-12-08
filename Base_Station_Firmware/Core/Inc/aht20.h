#ifndef __AHT20_H
#define __AHT20_H

#include "stm32f4xx_hal.h"

#define AHT20_ADDR (0x38 << 1)

typedef struct
{
    float Temperature;
    float Humidity;

}AHT20_t;

HAL_StatusTypeDef AHT20_Init(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef AHT20_Read(I2C_HandleTypeDef *hi2c,
                             AHT20_t *env);

#endif
