/*
 * arm_kinematics.c
 *
 *  Created on: Dec 9, 2026
 *      Author: amir_
 */

#ifndef INC_ARM_KINEMATICS_C_
#define INC_ARM_KINEMATICS_C_

#include <stdint.h>
#include <stdbool.h>

void convert_to_global(float weed_y, float weed_z,float global_cordinate[2]);
bool convert_to_step(float weed_y, float weed_z, uint16_t global_step[2]);

#endif /* INC_ARM_KINEMATICS_C_ */
