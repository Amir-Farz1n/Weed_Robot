/*
 * stepper_motor.c
 *
 *  Created on: Apr 28, 2026
 *      Author: amir_
 */


#include "stepper_motor.h"
#include "robot_state.h"

extern UART_HandleTypeDef huart3;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

void delay_uss(uint32_t us)
{
	__HAL_TIM_SET_COUNTER(&htim1,0);
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);

}

void stepper_motor_set(StepperMotor_t* motor,uint32_t step, uint32_t delay, uint8_t dir)
{
	HAL_GPIO_WritePin(motor->port, PIN(motor->pin_ena), GPIO_PIN_RESET);

	if (dir)
	{
		HAL_GPIO_WritePin(motor->port, PIN(motor->pin_dir), GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(motor->port, PIN(motor->pin_dir), GPIO_PIN_RESET);
	}

	for(int i=0; i<step; i++)
	{
		HAL_GPIO_WritePin(motor->port, PIN(motor->pin_pul), GPIO_PIN_SET);
		delay_uss(10);
		HAL_GPIO_WritePin(motor->port, PIN(motor->pin_pul), GPIO_PIN_RESET);
		delay_uss(delay);

	}
}

void servo_motor_set(uint32_t angel)
{
	uint32_t pulse = map(angel,0,180,850,4200);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);

}

int32_t map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max)
{
    return (x - in_min) * (out_max - out_min) /
           (in_max - in_min) + out_min;
}

void magnetron_set(WeedType weed_type)
{
	uint32_t time = 0;
	uint32_t duty_cycle = 0;
	uint32_t pulse;
	switch(weed_type)
	{
	case WEED_D:
		time = 45000;
		duty_cycle = 60;
		break;
	case WEED_B:
		time = 43000;
		duty_cycle = 60;
			break;
	case WEED_NONE:
		break;

	}

	pulse = (int)((duty_cycle*4544)/100);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
	HAL_Delay(time);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);


}
