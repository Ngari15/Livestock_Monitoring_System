#include "aht20.h"

static uint8_t cmd[3] = {0xAC,0x33,0x00};
static uint8_t rx[6];

HAL_StatusTypeDef AHT20_Init(I2C_HandleTypeDef *hi2c)
{
    HAL_Delay(50);

    return HAL_OK;
}

HAL_StatusTypeDef AHT20_Read(I2C_HandleTypeDef *hi2c,
                             AHT20_t *env)
{
    uint32_t rawHumidity;
    uint32_t rawTemperature;

    if(HAL_I2C_Master_Transmit(hi2c,
                               AHT20_ADDR,
                               cmd,
                               3,
                               100)!=HAL_OK)
        return HAL_ERROR;

    HAL_Delay(80);

    if(HAL_I2C_Master_Receive(hi2c,
                              AHT20_ADDR,
                              rx,
                              6,
                              100)!=HAL_OK)
        return HAL_ERROR;

    rawHumidity=((uint32_t)rx[1]<<12)|
                ((uint32_t)rx[2]<<4)|
                ((rx[3]&0xF0)>>4);

    rawTemperature=((uint32_t)(rx[3]&0x0F)<<16)|
                    ((uint32_t)rx[4]<<8)|
                    rx[5];

    env->Humidity=
            rawHumidity*100.0f/1048576.0f;

    env->Temperature=
            rawTemperature*200.0f/1048576.0f-50.0f;

    return HAL_OK;
}
