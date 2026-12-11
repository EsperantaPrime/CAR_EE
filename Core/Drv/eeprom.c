//硬件层:AT24C02铁电EEPROM读写,分页写与长数据写入,封装I2C句柄
#include "eeprom.h"

//检测器件是否应答
//trials次尝试,每次超时timeout毫秒
HAL_StatusTypeDef AT24C02_IsDeviceReady(void)
{
	return HAL_I2C_IsDeviceReady(&I2C_HANDLE, AT24C02_ADDRESS, AT24C02_TRIALS, AT24C02_TIMEOUT);
}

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

//在单页内连续写多个字节
//bufferlength不能超过页大小,超出会回卷到页首
HAL_StatusTypeDef AT24C02_WriteInOnePage(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength)
{
	if(bufferlength > AT24C02_PAGE_SIZE)
	{
		return HAL_ERROR;
	}
	return HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
		pBuffer, bufferlength, AT24C02_TIMEOUT);
}

//写大于8个字节的长数据
//超过页大小时自动分页写,每页之间延时等待写周期完成
HAL_StatusTypeDef AT24C02_WriteLongData(uint16_t MemAddress, uint8_t *pBuffer, uint16_t bufferlength)
{
	uint16_t i;
	uint16_t pagecount;
	uint8_t leftbytes;
	uint8_t *pt = pBuffer;
	HAL_StatusTypeDef result = HAL_ERROR;

	if(bufferlength > AT24C02_BYTES)
	{
		return HAL_ERROR;
	}
	//不足一页直接写
	if(bufferlength <= AT24C02_PAGE_SIZE)
	{
		return HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
			pBuffer, bufferlength, AT24C02_TIMEOUT);
	}

	//按整页数循环写
	pagecount = bufferlength / AT24C02_PAGE_SIZE;
	for(i = 0; i < pagecount; i++)
	{
		result = HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
			pt, AT24C02_PAGE_SIZE, AT24C02_TIMEOUT);
		if(result != HAL_OK)
		{
			return result;
		}
		//缓冲区地址和存储地址同时后移一页
		pt += AT24C02_PAGE_SIZE;
		MemAddress += AT24C02_PAGE_SIZE;
		//等待EEPROM内部写周期结束
		HAL_Delay(5);
	}

	//写不足一页的剩余字节
	leftbytes = bufferlength % AT24C02_PAGE_SIZE;
	if(leftbytes > 0)
	{
		result = HAL_I2C_Mem_Write(&I2C_HANDLE, AT24C02_ADDRESS, MemAddress, AT24C02_ADDRESS_SIZE,
			pt, leftbytes, AT24C02_TIMEOUT);
	}
	return result;
}
