
/**
 * @copyright (C) 2017 Melexis N.V.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
 /**
 * As the timings depend heavily on the MCU in use, it is recommended
 * to make sure that the proper timings are achieved. For that purpose
 * an oscilloscope might be needed to strobe the SCL and SDA signals.
 * The Wait(int) function could be modified in order to better
 * trim the frequency. For coarse setting of the frequency or
 * dynamic frequency change using the default function implementation,
 * �freqCnt� argument should be changed � lower value results in
 * higher frequency.
 */
 

#include "MLX90641_I2C_Driver.h"
#include "main.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/*Reads data from the sensors and stores thme in *data*/
 int MLX90641_I2CRead(uint8_t slaveAddr, uint16_t startAddress,uint16_t nMemAddressRead, uint16_t *data, I2C_HandleTypeDef* hi2c)
{
		//variables needed for initialization
		//to monitor the state of transfer  
	
		//counters
		int cnt = 0;
    int i = 0;

		//initializing the storing variables
    //the size is defined from datasheet
		uint8_t pData[1664]={0};

		uint8_t flag = 0;
		uint32_t temp = nMemAddressRead;
		
		do{
			//read data from EEPROM in DMA mode
			flag = HAL_I2C_Mem_Read(hi2c, slaveAddr<<1, startAddress, I2C_MEMADD_SIZE_16BIT, pData, nMemAddressRead*2, 1000);
		} while (flag == HAL_BUSY);

		nMemAddressRead = temp;
		
		//uint8_t* is passed in a uint16_t* variable
		//the for runs from 0 till half the number of the bits read
		for(cnt=0; cnt < nMemAddressRead; cnt++)
    {
			//or i=2*cnt
			i=cnt<<1;
			*data++ = (int)pData[i]*256 + (int)pData[i+1];
		}
		//in case of no error
		return 0;
}

int MLX90641_I2CWrite(uint8_t slaveAddr, uint16_t writeAddress, uint16_t data,I2C_HandleTypeDef* hi2c)
{
		//cmd variable to write to EEPROM
		uint8_t cmd[2] = {0,0};		
    cmd[0] = data >> 8;
    cmd[1] = data & 0x00FF;

		uint8_t flag = 0;
		do
		{
			//write data to EEPROM in DMA mode
			flag = HAL_I2C_Mem_Write(hi2c, slaveAddr<<1, writeAddress, I2C_MEMADD_SIZE_16BIT, cmd, 2, 1000);
		}while (flag == HAL_BUSY);

		//in case of no error		
		return 0;
}
