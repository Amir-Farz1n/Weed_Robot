/*
 * drive_wheel.c
 *
 *  Created on: Jun 23, 2026
 *      Author: amir_
 */

#include "main.h"
#include "drive_wheel.h"

extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart3;

#define MCP4725_ADDR (0x62<<1)

void wheel_set_velocity(DriveWheel_t *wheel,uint8_t speed, uint8_t dir)
{
	if(dir)
	{
		HAL_GPIO_WritePin(wheel->port_dir, wheel->pin_dir,GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(wheel->port_dir, wheel->pin_dir,GPIO_PIN_RESET);
	}

	if(speed>3){speed=3;}
	switch(speed)
	{
	case 0:
		Set_MCP4725_Voltage(wheel->hi2c_port_acc, 737);
		break;
	case 1:
		Set_MCP4725_Voltage(wheel->hi2c_port_acc, 1229);
		break;
	case 2:
		Set_MCP4725_Voltage(wheel->hi2c_port_acc, 2048);
		break;
	case 3:
		Set_MCP4725_Voltage(wheel->hi2c_port_acc, 2867);
		break;
	}


}

HAL_StatusTypeDef Set_MCP4725_Voltage(I2C_HandleTypeDef *hi2c,uint16_t value)
{

	if (value>4095){value=4095;}
	uint8_t data[3];
	data[0] = 0x40;
	data[1] = value >> 4;
	data[2] = (value & 0x0F)<< 4;

	HAL_StatusTypeDef status;
	status = HAL_I2C_Master_Transmit(hi2c, MCP4725_ADDR, data, 3, 100);

	return status;

}
