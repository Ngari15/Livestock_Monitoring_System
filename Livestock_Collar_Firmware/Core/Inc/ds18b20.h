
#ifndef DS18B20_H
#define DS18B20_H

#include <stdint.h>

typedef enum
{
    DS18B20_OK = 0,
    DS18B20_ERROR_PARAMETER,
    DS18B20_ERROR_NO_SENSOR,
    DS18B20_ERROR_CONVERSION_TIMEOUT,
    DS18B20_ERROR_CRC

} ds18b20_status_t;


void DS18B20_Init(void);

ds18b20_status_t DS18B20_StartConversion(void);

ds18b20_status_t DS18B20_ReadTemperature(float *temperature_c);

#endif
