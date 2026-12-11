//硬件层:AT24C02铁电EEPROM读写,分页写与长数据写入,封装I2C句柄
#pragma once

#include "main.h"
#include "i2c.h"

#define I2C_HANDLE 				hi2c1
#define AT24C02_ADDRESS 		0xA0

#define AT24C02_PAGE_SIZE 		8
#define AT24C02_BYTES 			(uint16_t)256
#define AT24C02_TIMEOUT			200
#define AT24C02_TRIALS			10
#define AT24C02_ADDRESS_SIZE	I2C_MEMADD_SIZE_8BIT 		

HAL_StatusTypeDef AT24C02_IsDeviceReady(void);
HAL_StatusTypeDef AT24C02_WriteOneByte(uint16_t MemAddress, uint8_t Data);
HAL_StatusTypeDef AT24C02_ReadOneByte(uint16_t MemAddress, uint8_t *Data);
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength);
HAL_StatusTypeDef AT24C02_WriteInOnePage(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength);
HAL_StatusTypeDef AT24C02_WriteLongData(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength);
