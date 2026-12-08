
# Livestock Monitoring System

## Overview
Embedded firmware for a multi-modal livestock
monitoring system using STM32, LoRa and IoT.

## System Components

### 1. Livestock Collar
- STM32F411CEU6
- MPU9250 motion sensor
- DS18B20 temperature sensor
- SX1276 LoRa communication
- Embedded AI activity classification
- Battery voltage monitoring

### 2. Base Station
- STM32F411CEU6
- SX1276 LoRa receiver
- AHT20 environmental sensor
- SIM800L GSM module
- ThingSpeak cloud integration

## Repository Structure

- Livestock_Collar_Firmware/
- Base_Station_Receiver_Firmware/

## Development Tools
- STM32CubeIDE
- STM32CubeMX
- Embedded C
- ST Edge AI

## Communication
The collar transmits livestock monitoring
data to the base station using LoRa.

The base station forwards collected data
to ThingSpeak using the SIM800L GSM module.
