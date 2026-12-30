//驱动层:AT24C02 EEPROM读写,经I2C1
#pragma once

#include "main.h"
#include "i2c.h"
#include "config.h"

/* ---------------- 函数 ---------------- */
//写1字节
HAL_StatusTypeDef AT24C02_WriteOneByte(uint16_t memory_address, uint8_t data_byte);
//读1字节
HAL_StatusTypeDef AT24C02_ReadOneByte(uint16_t memory_address, uint8_t *data_byte);
//连续读多字节
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t memory_address, uint8_t *buffer_pointer, uint16_t buffer_length);
//写多字节,自动按8字节页切块
HAL_StatusTypeDef AT24C02_WriteLongData(uint16_t memory_address, uint8_t *buffer_pointer, uint16_t buffer_length);
