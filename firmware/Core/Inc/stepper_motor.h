/*
 * stepper_motor.h
 *
 *  Created on: Apr 28, 2026
 *      Author: amir_
 */

#ifndef INC_STEPPER_MOTOR_H_
#define INC_STEPPER_MOTOR_H_

#include "main.h"
#include <stdint.h>
#include "robot_state.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct
{
	/* GPIO Configuration*/
	GPIO_TypeDef* port;
	uint16_t pin_ena;
	uint16_t pin_dir;

	/*Timer Configuration*/
	TIM_HandleTypeDef *htim;
	uint32_t channel;
	uint32_t active_channel;
	uint32_t cc_flag;

	/*Motor State*/
	volatile uint32_t steps_remaining;
	volatile uint8_t motor_busy;
	volatile uint8_t step_high;
	volatile uint8_t stop_request;
	uint16_t off_ticks;

	/*Homing configuration*/
	GPIO_TypeDef* home_port;
	uint16_t home_pin;
	volatile uint8_t at_home;
	volatile uint8_t home_pending;
	volatile uint64_t home_last_edge;



} StepperMotor_t;
#define PIN(n)  ((uint16_t)(1U << (n)))

bool stepper_motor_set(StepperMotor_t* motor,uint32_t step, uint32_t delay, uint8_t dir);
void motor_set_compare(StepperMotor_t* motor);
void stepper_motor_stop(StepperMotor_t *motor);
void homing_init(StepperMotor_t* motor);
void servo_motor_set(uint32_t angel);
int32_t map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max);
void magnetron_set(WeedType weed_type);


#endif /* INC_STEPPER_MOTOR_H_ */
