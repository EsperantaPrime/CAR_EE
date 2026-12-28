//驱动层:AT24C02 EEPROM读写,经I2C1
#pragma once

#include "main.h"
#include "i2c.h"

/* ---------------- 宏定义 ---------------- */
#define I2C_HANDLE 				hi2c1
#define AT24C02_ADDRESS 		0xA0
#define AT24C02_PAGE_SIZE 		8
#define AT24C02_BYTES 			(uint16_t)256
#define AT24C02_TIMEOUT			200
#define AT24C02_ADDRESS_SIZE	I2C_MEMADD_SIZE_8BIT

/* ---------------- 函数 ---------------- */
//写1字节
HAL_StatusTypeDef AT24C02_WriteOneByte(uint16_t memory_address, uint8_t data_byte);
//读1字节
HAL_StatusTypeDef AT24C02_ReadOneByte(uint16_t memory_address, uint8_t *data_byte);
//连续读多字节
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t memory_address, uint8_t *buffer_pointer, uint16_t buffer_length);
//写多字节,自动按8字节页切块
HAL_StatusTypeDef AT24C02_WriteLongData(uint16_t memory_address, uint8_t *buffer_pointer, uint16_t buffer_length);
