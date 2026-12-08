#include "ak8963.h"

static uint8_t rx[7];

HAL_StatusTypeDef AK8963_Init(I2C_HandleTypeDef *hi2c,
                              AK8963_t *mag)
{
    uint8_t data;
    uint8_t asa[3];

    /* Power Down */

    data = 0x00;

    if(HAL_I2C_Mem_Write(hi2c,
                         AK8963_ADDR,
                         AK8963_CNTL1,
                         1,
                         &data,
                         1,
                         100)!=HAL_OK)
        return HAL_ERROR;

    HAL_Delay(20);

    /* Fuse ROM Access Mode */

    data = 0x0F;

    if(HAL_I2C_Mem_Write(hi2c,
                         AK8963_ADDR,
                         AK8963_CNTL1,
                         1,
                         &data,
                         1,
                         100)!=HAL_OK)
        return HAL_ERROR;

    HAL_Delay(20);

    /* Read Factory Calibration */

    if(HAL_I2C_Mem_Read(hi2c,
                        AK8963_ADDR,
                        AK8963_ASAX,
                        1,
                        asa,
                        3,
                        100)!=HAL_OK)
        return HAL_ERROR;

    mag->ASA_X=((asa[0]-128)/256.0f)+1.0f;
    mag->ASA_Y=((asa[1]-128)/256.0f)+1.0f;
    mag->ASA_Z=((asa[2]-128)/256.0f)+1.0f;

    /* Power Down Again */

    data=0x00;

    HAL_I2C_Mem_Write(hi2c,
                      AK8963_ADDR,
                      AK8963_CNTL1,
                      1,
                      &data,
                      1,
                      100);

    HAL_Delay(20);

    /* Continuous Measurement Mode 2
       16-bit
       100 Hz */

    data=0x16;

    if(HAL_I2C_Mem_Write(hi2c,
                         AK8963_ADDR,
                         AK8963_CNTL1,
                         1,
                         &data,
                         1,
                         100)!=HAL_OK)
        return HAL_ERROR;

    HAL_Delay(20);

    return HAL_OK;
}

HAL_StatusTypeDef AK8963_Read(I2C_HandleTypeDef *hi2c,
                              AK8963_t *mag)
{
    uint8_t status;

    /* Check Data Ready */

    if(HAL_I2C_Mem_Read(hi2c,
                        AK8963_ADDR,
                        AK8963_ST1,
                        1,
                        &status,
                        1,
                        100)!=HAL_OK)
        return HAL_ERROR;

    if(!(status & 0x01))
        return HAL_BUSY;

    /* Read X,Y,Z and ST2 */

    if(HAL_I2C_Mem_Read(hi2c,
                        AK8963_ADDR,
                        AK8963_HXL,
                        1,
                        rx,
                        7,
                        100)!=HAL_OK)
        return HAL_ERROR;

    mag->RawX=(int16_t)((rx[1]<<8)|rx[0]);
    mag->RawY=(int16_t)((rx[3]<<8)|rx[2]);
    mag->RawZ=(int16_t)((rx[5]<<8)|rx[4]);

    mag->Mx = mag->RawX * 0.15f * mag->ASA_X;
    mag->My = mag->RawY * 0.15f * mag->ASA_Y;
    mag->Mz = mag->RawZ * 0.15f * mag->ASA_Z;

    return HAL_OK;
}
