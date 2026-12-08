
#include "main.h"
#include "onewire.h"

/* DS18B20 DATA connection */
#define ONEWIRE_PORT GPIOB
#define ONEWIRE_PIN  GPIO_PIN_7


/* Microsecond delay using Cortex-M4 DWT */

static void OneWire_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;

    uint32_t cycles =
        (SystemCoreClock / 1000000U) * us;

    while ((DWT->CYCCNT - start) < cycles)
    {
        __NOP();
    }
}


/* Restore the previous interrupt state */

static void OneWire_RestoreInterrupts(uint32_t primask)
{
    if (primask == 0U)
    {
        __enable_irq();
    }
}


/* Initialize the 1-Wire interface */

void OneWire_Init(void)
{
    /* Enable trace and DWT cycle counter */

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* Release DATA line */

    HAL_GPIO_WritePin(
        ONEWIRE_PORT,
        ONEWIRE_PIN,
        GPIO_PIN_SET
    );
}


/* Reset the bus and detect sensor presence */

uint8_t OneWire_Reset(void)
{
    uint8_t presence;

    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    /* Master reset pulse */

    HAL_GPIO_WritePin(
        ONEWIRE_PORT,
        ONEWIRE_PIN,
        GPIO_PIN_RESET
    );

    OneWire_DelayUs(480);

    /* Release bus */

    HAL_GPIO_WritePin(
        ONEWIRE_PORT,
        ONEWIRE_PIN,
        GPIO_PIN_SET
    );

    /* Wait before sampling presence */

    OneWire_DelayUs(70);

    presence =
        (HAL_GPIO_ReadPin(ONEWIRE_PORT, ONEWIRE_PIN)
         == GPIO_PIN_RESET) ? 1U : 0U;

    OneWire_RestoreInterrupts(primask);

    /* Complete reset timing */

    OneWire_DelayUs(410);

    return presence;
}


/* Write one bit to the sensor */

void OneWire_WriteBit(uint8_t bit)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    /* Start time slot */

    HAL_GPIO_WritePin(
        ONEWIRE_PORT,
        ONEWIRE_PIN,
        GPIO_PIN_RESET
    );

    if (bit != 0U)
    {
        /* Write logic 1 */

        OneWire_DelayUs(6);

        HAL_GPIO_WritePin(
            ONEWIRE_PORT,
            ONEWIRE_PIN,
            GPIO_PIN_SET
        );

        OneWire_DelayUs(64);
    }
    else
    {
        /* Write logic 0 */

        OneWire_DelayUs(60);

        HAL_GPIO_WritePin(
            ONEWIRE_PORT,
            ONEWIRE_PIN,
            GPIO_PIN_SET
        );

        OneWire_DelayUs(10);
    }

    OneWire_RestoreInterrupts(primask);
}


/* Read one bit from the sensor */

uint8_t OneWire_ReadBit(void)
{
    uint8_t bit;

    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    /* Initiate read time slot */

    HAL_GPIO_WritePin(
        ONEWIRE_PORT,
        ONEWIRE_PIN,
        GPIO_PIN_RESET
    );

    OneWire_DelayUs(3);

    /* Release bus */

    HAL_GPIO_WritePin(
        ONEWIRE_PORT,
        ONEWIRE_PIN,
        GPIO_PIN_SET
    );

    OneWire_DelayUs(10);

    /* Sample DATA line */

    bit = (HAL_GPIO_ReadPin(ONEWIRE_PORT, ONEWIRE_PIN)
           == GPIO_PIN_SET) ? 1U : 0U;

    OneWire_DelayUs(53);

    OneWire_RestoreInterrupts(primask);

    return bit;
}


/* Write one byte, least significant bit first */

void OneWire_WriteByte(uint8_t data)
{
    for (uint8_t i = 0; i < 8; i++)
    {
        OneWire_WriteBit(data & 0x01U);

        data >>= 1;
    }
}


/* Read one byte, least significant bit first */

uint8_t OneWire_ReadByte(void)
{
    uint8_t data = 0U;

    for (uint8_t i = 0; i < 8; i++)
    {
        if (OneWire_ReadBit())
        {
            data |= (1U << i);
        }
    }

    return data;
}
