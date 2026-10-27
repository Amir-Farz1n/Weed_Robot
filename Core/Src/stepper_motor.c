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

static volatile uint32_t steps_remaining = 0;
static volatile uint8_t motor_busy = 0;
static volatile uint8_t step_high = 0;

static uint16_t off_ticks;


void stepper_motor_set(StepperMotor_t* motor,uint32_t step, uint32_t delay, uint8_t dir)
{
	if(motor_busy)
	{
		return HAL_ERROR;
	}
	if(step == 0)
	{
		return HAL_OK;
	}

	HAL_GPIO_WritePin(motor->port, PIN(motor->pin_ena), GPIO_PIN_RESET);

	if (dir)
	{
		HAL_GPIO_WritePin(motor->port, PIN(motor->pin_dir), GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(motor->port, PIN(motor->pin_dir), GPIO_PIN_RESET);
	}

	steps_remaining = step;
	off_ticks = delay;
	step_high = 0;
	motor_busy = 1;
	uint16_t first_compare = (uint16_t)(__HAL_GET_COUNTER(&htim3)+ 1000U);
	__HAL_SET_COMPARE(&htim3,TIM_CHANNEL_2,first_compare);
	__HAL_CLEAR_FLAG(&htim3,TIM_FLAG_CC2);
	HAL_StatusTypeDef stauts = HAL_TIM_OC_START_IT(&htim3,TIM_CHANNEL_2);

	if(status != HAL_OK)
	{
		motor_busy = 0;
	}

	return status;

}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
	{
		uint16_t interval;
		step_high = !step_high;
		if(step_high)
		{
			interval = 10U;
		}
		else
		{
			step_remaining--;
			if(step_remaining == 0)
			{
				HAL_TIM_OC_STOP_IT(&htim3,TIM_CHANNEL_2);
				motor_busy = 0;
				return;
			}
			interval = off_tick;

		}
		uint16_t previous_compare = (uint16_t)__HAL_GET_COMPARE(&htim3,TIM_CHANNEL_2);
		uint16_t next_compare = (uint16_t)(previous_compare + interval);
		__HAL_SET_COMPARE(&htim3,TIM_CHANNEL_2,next_compare);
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
