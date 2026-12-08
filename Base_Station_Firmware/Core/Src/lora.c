/*
 * lora.c
 *
 * Created on: 12 Nov 2026
 * Author: Dave
 */

#include "main.h"
#include "lora.h"
#include <stddef.h>

extern SPI_HandleTypeDef hspi1;

/* RFM95W connections */
#define LORA_NSS_PORT       GPIOA
#define LORA_NSS_PIN        GPIO_PIN_4

#define LORA_RESET_PORT     GPIOB
#define LORA_RESET_PIN      GPIO_PIN_0

/* SX1276 registers */
#define REG_FIFO                0x00
#define REG_OP_MODE             0x01

#define REG_FRF_MSB             0x06
#define REG_FRF_MID             0x07
#define REG_FRF_LSB             0x08

#define REG_PA_CONFIG           0x09

#define REG_FIFO_ADDR_PTR       0x0D
#define REG_FIFO_TX_BASE        0x0E
#define REG_FIFO_RX_BASE        0x0F

#define REG_FIFO_RX_CURRENT     0x10
#define REG_IRQ_FLAGS           0x12
#define REG_RX_NB_BYTES         0x13

#define REG_MODEM_CONFIG1       0x1D
#define REG_MODEM_CONFIG2       0x1E

#define REG_PREAMBLE_MSB        0x20
#define REG_PREAMBLE_LSB        0x21
#define REG_PAYLOAD_LENGTH      0x22

#define REG_MODEM_CONFIG3       0x26
#define REG_SYNC_WORD           0x39

#define REG_VERSION             0x42

#define LORA_MAX_PAYLOAD_SIZE 128U


/* --------------------------------------------------
 * RESET RADIO
 * -------------------------------------------------- */

void LoRa_Reset(void)
{
    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_SET);

    HAL_GPIO_WritePin(LORA_RESET_PORT,
                      LORA_RESET_PIN,
                      GPIO_PIN_RESET);

    HAL_Delay(10);

    HAL_GPIO_WritePin(LORA_RESET_PORT,
                      LORA_RESET_PIN,
                      GPIO_PIN_SET);

    HAL_Delay(10);
}


/* --------------------------------------------------
 * READ REGISTER
 * -------------------------------------------------- */

uint8_t LoRa_ReadRegister(uint8_t address)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0};

    tx[0] = address & 0x7F;
    tx[1] = 0x00;

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 100);

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        return 0xFF;
    }

    return rx[1];
}


/* --------------------------------------------------
 * WRITE REGISTER
 * -------------------------------------------------- */

HAL_StatusTypeDef LoRa_WriteRegister(uint8_t address,
                                     uint8_t value)
{
    uint8_t tx[2];

    tx[0] = address | 0x80;
    tx[1] = value;

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(&hspi1, tx, 2, 100);

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_SET);

    return status;
}


/* --------------------------------------------------
 * READ RADIO VERSION
 * -------------------------------------------------- */

uint8_t LoRa_ReadVersion(void)
{
    return LoRa_ReadRegister(REG_VERSION);
}


/* --------------------------------------------------
 * INITIALIZE LORA RADIO
 * -------------------------------------------------- */

uint8_t LoRa_Init(void)
{
    /* Reset radio */
    LoRa_Reset();

    /* Enter FSK sleep mode */
    if (LoRa_WriteRegister(REG_OP_MODE, 0x00) != HAL_OK)
        return 0;

    HAL_Delay(10);

    /* Enable LoRa mode while in sleep */
    if (LoRa_WriteRegister(REG_OP_MODE, 0x80) != HAL_OK)
        return 0;

    HAL_Delay(10);

    /* Enter LoRa standby */
    if (LoRa_WriteRegister(REG_OP_MODE, 0x81) != HAL_OK)
        return 0;

    HAL_Delay(10);

    /* Frequency: 433 MHz */
    if (LoRa_WriteRegister(REG_FRF_MSB, 0x6C) != HAL_OK)
        return 0;

    if (LoRa_WriteRegister(REG_FRF_MID, 0x40) != HAL_OK)
        return 0;

    if (LoRa_WriteRegister(REG_FRF_LSB, 0x00) != HAL_OK)
        return 0;

    /* Bandwidth: 125 kHz
       Coding rate: 4/5
       Explicit header */
    if (LoRa_WriteRegister(REG_MODEM_CONFIG1, 0x72) != HAL_OK)
        return 0;

    /* Spreading factor: 7
       CRC enabled */
    if (LoRa_WriteRegister(REG_MODEM_CONFIG2, 0x74) != HAL_OK)
        return 0;

    /* Automatic gain control enabled */
    if (LoRa_WriteRegister(REG_MODEM_CONFIG3, 0x04) != HAL_OK)
        return 0;

    /* Preamble length: 8 */
    if (LoRa_WriteRegister(REG_PREAMBLE_MSB, 0x00) != HAL_OK)
        return 0;

    if (LoRa_WriteRegister(REG_PREAMBLE_LSB, 0x08) != HAL_OK)
        return 0;

    /* Private network sync word */
    if (LoRa_WriteRegister(REG_SYNC_WORD, 0x12) != HAL_OK)
        return 0;

    /* FIFO starting addresses */
    if (LoRa_WriteRegister(REG_FIFO_TX_BASE, 0x00) != HAL_OK)
        return 0;

    if (LoRa_WriteRegister(REG_FIFO_RX_BASE, 0x00) != HAL_OK)
        return 0;

    /* PA_BOOST configuration */
    if (LoRa_WriteRegister(REG_PA_CONFIG, 0x8D) != HAL_OK)
        return 0;

    HAL_Delay(10);

    if (LoRa_ReadRegister(REG_PA_CONFIG) != 0x8D)
        return 0;

    /* Verify operating mode */
    if (LoRa_ReadRegister(REG_OP_MODE) != 0x81)
        return 0;

    /* Verify frequency */
    if (LoRa_ReadRegister(REG_FRF_MSB) != 0x6C ||
        LoRa_ReadRegister(REG_FRF_MID) != 0x40 ||
        LoRa_ReadRegister(REG_FRF_LSB) != 0x00)
    {
        return 0;
    }

    /* Verify modem configuration */
    if (LoRa_ReadRegister(REG_MODEM_CONFIG1) != 0x72 ||
        LoRa_ReadRegister(REG_MODEM_CONFIG2) != 0x74 ||
        LoRa_ReadRegister(REG_MODEM_CONFIG3) != 0x04)
    {
        return 0;
    }

    return 1;
}


/* --------------------------------------------------
 * WRITE DATA INTO FIFO
 * -------------------------------------------------- */

HAL_StatusTypeDef LoRa_WriteFifo(uint8_t *data,
                                 uint8_t length)
{
    if (data == NULL ||
        length == 0 ||
        length > LORA_MAX_PAYLOAD_SIZE)
    {
        return HAL_ERROR;
    }

    uint8_t address = REG_FIFO | 0x80;

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(&hspi1, &address, 1, 100);

    if (status == HAL_OK)
    {
        status = HAL_SPI_Transmit(&hspi1,
                                  data,
                                  length,
                                  100);
    }

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_SET);

    return status;
}


/* --------------------------------------------------
 * READ DATA FROM FIFO
 * -------------------------------------------------- */

static HAL_StatusTypeDef LoRa_ReadFifo(uint8_t *data,
                                       uint8_t length)
{
    uint8_t address = REG_FIFO;

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(&hspi1, &address, 1, 100);

    if (status == HAL_OK)
    {
        status = HAL_SPI_Receive(&hspi1,
                                 data,
                                 length,
                                 100);
    }

    HAL_GPIO_WritePin(LORA_NSS_PORT,
                      LORA_NSS_PIN,
                      GPIO_PIN_SET);

    return status;
}


/* --------------------------------------------------
 * TRANSMIT PACKET
 *
 * Return values:
 * 1 = Transmission successful
 * 0 = Transmission timeout
 * 2 = Invalid data or SPI error
 * 3 = Failed to enter standby
 * 4 = Unexpected operating mode before TX
 * -------------------------------------------------- */

uint8_t LoRa_Transmit(uint8_t *data,
                      uint8_t length,
                      uint32_t timeout_ms)
{
    if (data == NULL ||
        length == 0 ||
        length > LORA_MAX_PAYLOAD_SIZE)
    {
        return 20;
    }

    /* STEP 1: Enter standby */
    if (LoRa_WriteRegister(REG_OP_MODE, 0x81) != HAL_OK)
        return 21;

    HAL_Delay(5);

    if (LoRa_ReadRegister(REG_OP_MODE) != 0x81)
        return 3;

    /* STEP 2: Clear previous interrupt flags */
    if (LoRa_WriteRegister(REG_IRQ_FLAGS, 0xFF) != HAL_OK)
        return 22;

    /* STEP 3: Set FIFO pointer */
    if (LoRa_WriteRegister(REG_FIFO_ADDR_PTR, 0x00) != HAL_OK)
        return 23;

    /* STEP 4: Write payload into FIFO */
    if (LoRa_WriteFifo(data, length) != HAL_OK)
        return 24;

    /* STEP 5: Set payload length */
    if (LoRa_WriteRegister(REG_PAYLOAD_LENGTH, length) != HAL_OK)
        return 25;

    /* Verify radio is still in standby */
    if (LoRa_ReadRegister(REG_OP_MODE) != 0x81)
        return 4;

    /* STEP 6: Request TX mode */
    if (LoRa_WriteRegister(REG_OP_MODE, 0x83) != HAL_OK)
        return 27;

    HAL_Delay(2);

    uint8_t mode_after_tx = LoRa_ReadRegister(REG_OP_MODE);

    if (mode_after_tx != 0x83)
        return (uint8_t)(10 + mode_after_tx);

    /* STEP 7: Wait for TxDone interrupt */
    uint32_t start_time = HAL_GetTick();

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        uint8_t irq = LoRa_ReadRegister(REG_IRQ_FLAGS);

        if (irq == 0xFF)
            return 26;

        if (irq & 0x08)
        {
            LoRa_WriteRegister(REG_OP_MODE, 0x81);
            LoRa_WriteRegister(REG_IRQ_FLAGS, 0xFF);

            return 1;
        }

        HAL_Delay(1);
    }

    LoRa_WriteRegister(REG_OP_MODE, 0x81);
    LoRa_WriteRegister(REG_IRQ_FLAGS, 0xFF);

    return 0;
}


/* --------------------------------------------------
 * START CONTINUOUS RECEIVE
 *
 * Clears the interrupt flags and puts the radio into
 * continuous receive mode.
 *
 * Declared in lora.h as: void LoRa_StartRx(void);
 * (so it must NOT be static)
 * -------------------------------------------------- */

void LoRa_StartRx(void)
{
    LoRa_WriteRegister(REG_IRQ_FLAGS, 0xFF);
    LoRa_WriteRegister(REG_OP_MODE, 0x85);
}


/* --------------------------------------------------
 * RECEIVE PACKET
 *
 * The radio is put into continuous receive ONCE and then
 * stays there between calls, so a packet is never aborted
 * by the end of a timeout window.
 *
 * Return values:
 * 1 = Packet received
 * 0 = Receive timeout (radio keeps listening)
 * 2 = CRC error
 * 3 = Invalid data or SPI error
 * -------------------------------------------------- */

uint8_t LoRa_Receive(uint8_t *data,
                     uint8_t *length,
                     uint32_t timeout_ms)
{
    if (data == NULL || length == NULL)
        return 3;

    *length = 0;

    /* Start receiving only if the radio is not already receiving.
       If it is, leave it alone, and do NOT clear the IRQ flags, so a
       packet that arrived between two calls is still picked up. */
    uint8_t mode = LoRa_ReadRegister(REG_OP_MODE);

    if (mode == 0xFF)
        return 3;

    if (mode != 0x85)
    {
        if (LoRa_WriteRegister(REG_IRQ_FLAGS, 0xFF) != HAL_OK)
            return 3;

        if (LoRa_WriteRegister(REG_OP_MODE, 0x85) != HAL_OK)
            return 3;
    }

    uint32_t start_time = HAL_GetTick();

    do
    {
        uint8_t irq = LoRa_ReadRegister(REG_IRQ_FLAGS);

        if (irq == 0xFF)
            return 3;

        /* Packet received */
        if (irq & 0x40)
        {
            /* CRC error */
            if (irq & 0x20)
            {
                LoRa_StartRx();
                return 2;
            }

            uint8_t current_address =
                LoRa_ReadRegister(REG_FIFO_RX_CURRENT);

            uint8_t received_bytes =
                LoRa_ReadRegister(REG_RX_NB_BYTES);

            if (received_bytes > LORA_MAX_PAYLOAD_SIZE)
            {
                LoRa_StartRx();
                return 3;
            }

            /* Point FIFO to the received packet */
            if (LoRa_WriteRegister(REG_FIFO_ADDR_PTR,
                                   current_address) != HAL_OK)
            {
                LoRa_StartRx();
                return 3;
            }

            /* Read packet from FIFO */
            if (received_bytes > 0)
            {
                if (LoRa_ReadFifo(data, received_bytes) != HAL_OK)
                {
                    LoRa_StartRx();
                    return 3;
                }
            }

            *length = received_bytes;

            /* Clear flags and go straight back to listening */
            LoRa_StartRx();

            return 1;
        }

        HAL_Delay(1);

    } while ((HAL_GetTick() - start_time) < timeout_ms);

    /* No packet yet - the radio stays in continuous receive */
    return 0;
}
