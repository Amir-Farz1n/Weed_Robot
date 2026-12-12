/*
 * stepper_motor.c
 *
 *  Created on: Apr 28, 2026
 *      Author: amir_
 */


#include "stepper_motor.h"
#include "robot_state.h"
#include <stdint.h>
#include <stdbool.h>

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim2;

extern StepperMotor_t motor_y, motor_x;

bool stepper_motor_set(StepperMotor_t* motor,uint32_t step, uint32_t delay, uint8_t dir)
{
	if(motor->motor_busy)
	{
		return false;
	}
	if(step == 0)
	{
		return true;
	}
	if(motor->at_home && dir && (motor == &motor_x))
	{
		return false;
	}
	if(motor->at_home && !dir && (motor == &motor_y))
	{
		return false;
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

	motor->steps_remaining = step;
	motor->off_ticks = delay;
	motor->step_high = 0U;
	motor->motor_busy = 1U;
	motor->stop_request = 0U;
	uint16_t first_compare = (uint16_t)(__HAL_TIM_GET_COUNTER(motor->htim)+ motor->off_ticks);
	__HAL_TIM_SET_COMPARE(motor->htim, motor->channel, first_compare);
	__HAL_TIM_CLEAR_FLAG(motor->htim, motor->cc_flag);
	HAL_StatusTypeDef status = HAL_TIM_OC_Start_IT(motor->htim, motor->channel);

	if(status != HAL_OK)
	{
		motor->steps_remaining = 0U;
		motor->motor_busy = 0U;
		return false;
	}

	return true;

}

void motor_set_compare(StepperMotor_t *motor)
{
	if (!motor->motor_busy || motor->steps_remaining == 0U)
	    {
	        return;
	    }
	uint16_t interval;
	motor->step_high = !motor->step_high;
	if(motor->step_high)
	{
		interval = 10U;
	}
	else
	{
		motor->steps_remaining--;
		if(motor->steps_remaining == 0 || motor->stop_request == 1)
		{
			HAL_TIM_OC_Stop_IT(motor->htim, motor->channel);
			motor->motor_busy = 0U;
			motor->steps_remaining = 0U;
			motor->stop_request = 0U;
			return;
		}
		interval = motor->off_ticks;

	}
	uint16_t previous_compare = (uint16_t)__HAL_TIM_GET_COMPARE(motor->htim, motor->channel);
	uint16_t next_compare = (uint16_t)(previous_compare + interval);
	__HAL_TIM_SET_COMPARE(motor->htim, motor->channel, next_compare);
}

void stepper_motor_stop(StepperMotor_t *motor)
{
	motor->stop_request = 1U;
}


void homing_init(StepperMotor_t* motor)
{
	if(!motor->motor_busy)
	{
		motor->at_home = (HAL_GPIO_ReadPin(motor->home_port, motor->home_pin) == GPIO_PIN_SET);
		if(motor->at_home)
		{
			motor->home_pending = 0U;
			return;
		}

		motor->home_pending = 1U;
		if(motor == &motor_x)
		{
			stepper_motor_set(motor,60000,3000, 1);
		}
		else if(motor == &motor_y)
		{
			stepper_motor_set(motor,60000,3000, 0);
		}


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
