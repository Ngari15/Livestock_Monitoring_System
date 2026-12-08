
#include "ds18b20.h"
#include "onewire.h"

#include <stddef.h>


/* DS18B20 commands */
#define DS18B20_SKIP_ROM          0xCCU
#define DS18B20_CONVERT_T          0x44U
#define DS18B20_READ_SCRATCHPAD    0xBEU


/* Calculate Dallas/Maxim CRC-8 */
static uint8_t DS18B20_CRC8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;

    for (uint8_t i = 0U; i < length; i++)
    {
        uint8_t inbyte = data[i];

        for (uint8_t j = 0U; j < 8U; j++)
        {
            uint8_t mix = (crc ^ inbyte) & 0x01U;

            crc >>= 1U;

            if (mix != 0U)
            {
                crc ^= 0x8CU;
            }

            inbyte >>= 1U;
        }
    }

    return crc;
}


/* Initialize DS18B20 */
void DS18B20_Init(void)
{
    OneWire_Init();
}


/* Start temperature conversion */
ds18b20_status_t DS18B20_StartConversion(void)
{
    /* Reset bus and check for sensor presence */
    if (!OneWire_Reset())
    {
        return DS18B20_ERROR_NO_SENSOR;
    }

    /* Select all devices on the bus */
    OneWire_WriteByte(DS18B20_SKIP_ROM);

    /* Start temperature conversion */
    OneWire_WriteByte(DS18B20_CONVERT_T);

    /* Return immediately without waiting */
    return DS18B20_OK;
}


/* Read temperature after conversion has completed */
ds18b20_status_t DS18B20_ReadTemperature(float *temperature_c)
{
    uint8_t scratchpad[9];

    if (temperature_c == NULL)
    {
        return DS18B20_ERROR_PARAMETER;
    }

    /* Reset bus and check for sensor presence */
    if (!OneWire_Reset())
    {
        return DS18B20_ERROR_NO_SENSOR;
    }

    /* Select the DS18B20 */
    OneWire_WriteByte(DS18B20_SKIP_ROM);

    /* Request scratchpad data */
    OneWire_WriteByte(DS18B20_READ_SCRATCHPAD);

    /* Read all 9 scratchpad bytes */
    for (uint8_t i = 0U; i < 9U; i++)
    {
        scratchpad[i] = OneWire_ReadByte();
    }

    /* Verify CRC */
    if (DS18B20_CRC8(scratchpad, 8U) != scratchpad[8])
    {
        return DS18B20_ERROR_CRC;
    }

    /* Extract signed temperature value */
    uint16_t raw_value =
        ((uint16_t)scratchpad[1] << 8U) |
        scratchpad[0];

    int16_t raw_temperature = (int16_t)raw_value;

    /* Convert raw value to degrees Celsius */
    *temperature_c = (float)raw_temperature / 16.0f;

    return DS18B20_OK;
}
