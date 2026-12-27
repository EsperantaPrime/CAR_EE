//驱动层:AT24C02 EEPROM读写,经I2C1
#include "eeprom.h"

//写1字节
HAL_StatusTypeDef AT24C02_WriteOneByte(uint16_t MemAddress, uint8_t Data)
{
	return HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE, &Data, 1, AT24C02_TIMEOUT);
}

//读1字节
HAL_StatusTypeDef AT24C02_ReadOneByte(uint16_t MemAddress, uint8_t *Data)
{
	return HAL_I2C_Mem_Read(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE, Data, 1, AT24C02_TIMEOUT);
}

//连续读多字节
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength)
{
	if(bufferlength > AT24C02_BYTES)
	{
		return HAL_ERROR;
	}
	return HAL_I2C_Mem_Read(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
		 pBuffer, bufferlength, AT24C02_TIMEOUT);
}

//写多字节:按8字节页边界切块,每块后等写周期
HAL_StatusTypeDef AT24C02_WriteLongData(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength)
{
	uint16_t done = 0;
	uint16_t chunk;
	uint16_t pageleft;
	HAL_StatusTypeDef result;

	if(bufferlength > AT24C02_BYTES) return HAL_ERROR;
	if(MemAddress + bufferlength > AT24C02_BYTES) return HAL_ERROR;

	while(done < bufferlength)
	{
		pageleft = AT24C02_PAGE_SIZE - (MemAddress % AT24C02_PAGE_SIZE);	//本页剩余字节
		chunk = bufferlength - done;
		if(chunk > pageleft) chunk = pageleft;

		result = HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
			pBuffer + done, chunk, AT24C02_TIMEOUT);
		if(result != HAL_OK) return result;

		MemAddress += chunk;
		done += chunk;
		HAL_Delay(5);
	}
	return HAL_OK;
}
