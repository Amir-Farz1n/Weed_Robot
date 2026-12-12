/*
 * drive_wheel.h
 *
 *  Created on: Jun 23, 2026
 *      Author: amir_
 */

#ifndef INC_DRIVE_WHEEL_H_
#define INC_DRIVE_WHEEL_H_

#define MCP4725_ADDR (0x62<<1)
typedef struct
{
	I2C_HandleTypeDef* hi2c_port_acc;
	GPIO_TypeDef* port_dir;
	uint16_t pin_dir;

} DriveWheel_t;

HAL_StatusTypeDef Set_MCP4725_Voltage(I2C_HandleTypeDef *hi2c, uint16_t value);
void wheel_set_velocity(DriveWheel_t *wheel,uint8_t speed, uint8_t dir);

#endif /* INC_DRIVE_WHEEL_H_ */
