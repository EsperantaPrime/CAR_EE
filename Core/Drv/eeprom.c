//驱动层:AT24C02 EEPROM读写,经I2C1
#include "eeprom.h"

//写1字节
HAL_StatusTypeDef AT24C02_WriteOneByte(uint16_t memory_address, uint8_t data_byte)
{
	return HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, memory_address, AT24C02_ADDRESS_SIZE, &data_byte, 1, AT24C02_TIMEOUT);
}

//读1字节
HAL_StatusTypeDef AT24C02_ReadOneByte(uint16_t memory_address, uint8_t *data_byte)
{
	return HAL_I2C_Mem_Read(&I2C_HANDLE, AT24C02_ADDRESS, memory_address, AT24C02_ADDRESS_SIZE, data_byte, 1, AT24C02_TIMEOUT);
}

//连续读多字节
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t memory_address, uint8_t *buffer_pointer, uint16_t buffer_length)
{
	if(buffer_length > AT24C02_BYTES)
	{
		return HAL_ERROR;
	}
	return HAL_I2C_Mem_Read(&I2C_HANDLE, AT24C02_ADDRESS, memory_address, AT24C02_ADDRESS_SIZE,
		 buffer_pointer, buffer_length, AT24C02_TIMEOUT);
}

//写多字节:按8字节页边界切块,每块后等写周期
HAL_StatusTypeDef AT24C02_WriteLongData(uint16_t memory_address, uint8_t *buffer_pointer, uint16_t buffer_length)
{
	uint16_t bytes_written = 0;
	uint16_t chunk_size;
	uint16_t page_remaining;
	HAL_StatusTypeDef operation_result;

	if(buffer_length > AT24C02_BYTES) return HAL_ERROR;
	if(memory_address + buffer_length > AT24C02_BYTES) return HAL_ERROR;

	while(bytes_written < buffer_length)
	{
		page_remaining = AT24C02_PAGE_SIZE - (memory_address % AT24C02_PAGE_SIZE);	//本页剩余字节
		chunk_size = buffer_length - bytes_written;
		if(chunk_size > page_remaining) chunk_size = page_remaining;

		operation_result = HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, memory_address, AT24C02_ADDRESS_SIZE,
			buffer_pointer + bytes_written, chunk_size, AT24C02_TIMEOUT);
		if(operation_result != HAL_OK) return operation_result;

		memory_address += chunk_size;
		bytes_written += chunk_size;
		HAL_Delay(5);
	}
	return HAL_OK;
}
