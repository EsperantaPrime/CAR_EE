//硬件层:AT24C02铁电EEPROM读写,分页写与长数据写入,封装I2C句柄
#include "eeprom.h"


//向指定地址写1个字节
HAL_StatusTypeDef AT24C02_WriteOneByte(uint16_t MemAddress, uint8_t Data)
{
	return HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE, &Data, 1, AT24C02_TIMEOUT);
}

//从指定地址读1个字节
//Data为读出数据的存放地址
HAL_StatusTypeDef AT24C02_ReadOneByte(uint16_t MemAddress, uint8_t *Data)
{
	return HAL_I2C_Mem_Read(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE, Data, 1, AT24C02_TIMEOUT);
}

//从指定地址连续读多个字节
//bufferlength不能超过芯片容量
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength)
{
	if(bufferlength > AT24C02_BYTES)
	{
		return HAL_ERROR;
	}
	return HAL_I2C_Mem_Read(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
		 pBuffer, bufferlength, AT24C02_TIMEOUT);
}


//写长数据:按AT24C02页边界(8字节)切块,跨页时自动分行并等待写周期
//注意:起始地址不对齐时不能直接按8字节写,否则会回卷覆盖本页前面的地址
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
		pageleft = AT24C02_PAGE_SIZE - (MemAddress % AT24C02_PAGE_SIZE);	//本页剩余可写字节数
		chunk = bufferlength - done;
		if(chunk > pageleft) chunk = pageleft;

		result = HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
			pBuffer + done, chunk, AT24C02_TIMEOUT);
		if(result != HAL_OK) return result;

		MemAddress += chunk;
		done += chunk;
		HAL_Delay(5);		//等EEPROM内部写周期结束
	}
	return HAL_OK;
}
