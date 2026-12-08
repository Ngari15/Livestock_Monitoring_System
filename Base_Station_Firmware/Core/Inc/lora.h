/*
 * lora.h
 *
 *  Created on: 12 Nov 2026
 *      Author: Dave
 */

#ifndef LORA_H
#define LORA_H

#include "main.h"
#include <stdint.h>

void LoRa_Reset(void);

uint8_t LoRa_ReadRegister(uint8_t address);

HAL_StatusTypeDef LoRa_WriteRegister(uint8_t address,
                                     uint8_t value);

uint8_t LoRa_ReadVersion(void);

uint8_t LoRa_Init(void);

uint8_t LoRa_Receive(uint8_t *data,
                     uint8_t *length,
                     uint32_t timeout_ms);

HAL_StatusTypeDef LoRa_WriteFifo(uint8_t *data, uint8_t length);

void LoRa_StartRx(void);

uint8_t LoRa_Transmit(uint8_t *data,
                      uint8_t length,
                      uint32_t timeout_ms);

#endif
