/*
 * auto_control.c
 *
 *  Created on: Dec 8, 2026
 *      Author: amir_
 */


#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "auto_control.h"
#include "main.h"
#include "stepper_motor.h"
#include "drive_wheel.h"
#include "robot_state.h"
#include "arm_kinematics.h"
#include <stdbool.h>


extern UART_HandleTypeDef huart3;
extern DriveWheel_t wheel_right, wheel_left;
extern StepperMotor_t motor_x, motor_y;
extern volatile float weed_x, weed_y, weed_z;
extern volatile WeedType weed_type;
uint16_t target_steps[2];

void auto_control(void)
{
	switch(robot_state)
		{
		case STATE_WAITING:
			HAL_UART_Transmit_IT(&huart3, (uint8_t*)"WAITING\r\n", 9);
			break;

		case STATE_SCANNING:
			HAL_UART_Transmit_IT(&huart3, (uint8_t*)"SCANNING!!\r\n", 12);
			wheel_set_velocity(&wheel_right, 1, 0);
			wheel_set_velocity(&wheel_left, 1, 0);
			break;

		case STATE_DETECTED:
			HAL_UART_Transmit_IT(&huart3, (uint8_t*)"DETECTED\r\nCoordinates Received\r\n", 32);
			wheel_set_velocity(&wheel_right, 0, 0);
			wheel_set_velocity(&wheel_left, 0, 0);
			break;

		case STATE_ACTUATING:
			HAL_UART_Transmit_IT(&huart3, (uint8_t*)"ACTUATING\r\n", 11);
			if(!convert_to_step(weed_y, weed_z, target_steps))
			{
				robot_state = STATE_WAITING;
				HAL_UART_Transmit_IT(&huart3, (uint8_t*)"ACTUATION FAILED\r\n", 18);
				break;
			}
			servo_motor_set(45);
			bool status_motor_x = stepper_motor_set(&motor_x,target_steps[0],3000, 0);
			bool status_motor_y = status_motor_x && stepper_motor_set(&motor_y,target_steps[1],3000, 1);
			if(!(status_motor_x && status_motor_y))
			{
				stepper_motor_stop(&motor_x);
				stepper_motor_stop(&motor_y);
				while(motor_x.motor_busy || motor_y.motor_busy);
				robot_state = STATE_WAITING;
				HAL_UART_Transmit_IT(&huart3, (uint8_t*)"ACTUATION FAILED\r\n", 18);
				break;
			}
			else
			{
				while(motor_x.motor_busy || motor_y.motor_busy);
				HAL_UART_Transmit_IT(&huart3, (uint8_t*)"ACTUATION DONE\r\n", 16);
				break;
			}


		case STATE_TREATING:
			HAL_UART_Transmit_IT(&huart3, (uint8_t*)"TREATING\r\n", 10);
			magnetron_set(weed_type);
			HAL_UART_Transmit_IT(&huart3, (uint8_t*)"TREATING DONE\r\n", 15);
			homing_init(&motor_x);
			homing_init(&motor_y);
			while(!motor_x.at_home || !motor_y.at_home || motor_x.motor_busy || motor_y.motor_busy);
			servo_motor_set(0);
			robot_state = STATE_WAITING;
			break;

			  }
}
