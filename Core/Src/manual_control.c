/*
 * manual_control.c
 *
 *  Created on: Jul 3, 2026
 *      Author: amir_
 */


#include "main.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "stepper_motor.h"
#include "drive_wheel.h"

extern UART_HandleTypeDef huart3;

extern volatile uint16_t channels[16];
extern StepperMotor_t motor_x, motor_y;
uint32_t servo_pulse;
extern DriveWheel_t wheel_right;
extern DriveWheel_t wheel_left;

void manual_control(void)
{
	//Stepper motor 1 control
	while(channels[2]>1200)
	{
		if(channels[2]<1400)
		{
			stepper_motor_set(&motor_x,1,6000, 0);
		}
		else if(channels[2]>= 1400 && channels[2]<1600 )
		{
			stepper_motor_set(&motor_x,1,4500, 0);
		}
		else if(channels[2]>= 1600)
		{
			stepper_motor_set(&motor_x,1,3000, 0);
		}

	}

	while(channels[2]<800)
		{
			if(channels[2] >= 600)
			{
				stepper_motor_set(&motor_x,1,6000, 1);
			}
			else if(channels[2] >= 400 && channels[2]<600 )
			{
				stepper_motor_set(&motor_x,1,4500, 1);
			}
			else if(channels[2] < 400 && channels[2]>100 )
			{
				stepper_motor_set(&motor_x,1,3000, 1);
			}
		}

	if ((channels[2]>800 && channels[2]<1200) || channels[2]==0)
	{
		stepper_motor_set(&motor_x,0,3000, 0);
	}
	//Stepper motor 2 control

	while(channels[3]>1200)
		{
			if(channels[3]<1400)
			{
				stepper_motor_set(&motor_y,1,4000, 0);
			}
			else if(channels[3]>= 1400 && channels[3]<1600 )
			{
				stepper_motor_set(&motor_y,1,3000, 0);
			}
			else if(channels[3]>= 1600)
			{
				stepper_motor_set(&motor_y,1,2000, 0);
			}

		}

		while(channels[3]<800)
			{
				if(channels[3] >= 600)
				{
					stepper_motor_set(&motor_y,1,4000, 1);
				}
				else if(channels[3] >= 400 && channels[3]<600 )
				{
					stepper_motor_set(&motor_y,1,3000, 1);
				}
				else if(channels[3] < 400 && channels[3]>100 )
				{
					stepper_motor_set(&motor_y,1,2000, 1);
				}
			}

		if ((channels[3]>800 && channels[3]<1200) || channels[3]==0)
		{
			stepper_motor_set(&motor_y,0,3000, 0);
		}


	//Servo motor control
	servo_pulse = map(channels[4],180,1800,0,180);
	servo_motor_set(servo_pulse);

	//Wheel control Forward-Backward motion
	if(channels[0]<1820 && channels[0]>1543 )
	{
		wheel_set_velocity(&wheel_left,3,0);
		wheel_set_velocity(&wheel_right,3,0);
	}
	else if(channels[0] <= 1543 && channels[0] > 1273 )
	{
		wheel_set_velocity(&wheel_left,2,0);
		wheel_set_velocity(&wheel_right,2,0);
	}
	else if(channels[0] <= 1273 && channels[0] >= 1143)
	{
		wheel_set_velocity(&wheel_left,1,0);
		wheel_set_velocity(&wheel_right,1,0);
	}
	else if(channels[0] <= 843 && channels[0] > 713)
	{
		wheel_set_velocity(&wheel_left,1,1);
		wheel_set_velocity(&wheel_right,1,1);
	}
	else if(channels[0] <= 713 && channels[0] > 443)
	{
		wheel_set_velocity(&wheel_left,2,1);
		wheel_set_velocity(&wheel_right,2,1);
	}
	else if(channels[0] <= 443 && channels[0] > 165)
	{
		wheel_set_velocity(&wheel_left,3,1);
		wheel_set_velocity(&wheel_right,3,1);
	}
	else
	{
		wheel_set_velocity(&wheel_left,0,0);
		wheel_set_velocity(&wheel_right,0,0);

	}

	//Wheel control Left-Right motion
	if(channels[0] < 1143 && channels[0] > 843)
	{
		if(channels[3] > 1200 && channels[3] < 1900)
		{
			wheel_set_velocity(&wheel_left,2,0);
			wheel_set_velocity(&wheel_right,2,1);
		}
		if(channels[3] > 165 && channels[3] < 800)
		{
			wheel_set_velocity(&wheel_left,2,1);
			wheel_set_velocity(&wheel_right,2,0);
		}
	}



}
