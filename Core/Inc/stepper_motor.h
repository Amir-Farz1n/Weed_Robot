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

typedef struct
{
	GPIO_TypeDef* port;
	uint16_t pin_ena;
	uint16_t pin_dir;
	uint16_t pin_pul;

} StepperMotor_t;
#define PIN(n)  ((uint16_t)(1U << (n)))

void delay_uss(uint32_t us);
void stepper_motor_set(StepperMotor_t* motor,uint32_t step, uint32_t delay, uint8_t dir);
void servo_motor_set(uint32_t angel);
int32_t map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max);
void magnetron_set(WeedType weed_type);


#endif /* INC_STEPPER_MOTOR_H_ */
