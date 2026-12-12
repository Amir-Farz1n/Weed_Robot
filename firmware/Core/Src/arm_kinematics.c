/*
 * arm_kinematics.c
 *
 *  Created on: Dec 9, 2026
 *      Author: amir_
 */

#include "arm_kinematics.h"
#include "main.h"
#include <math.h>

#define PI 3.14159265358979323846f
#define TILT_ANGLE (PI/12.0f)
#define Z_ANTENNA 200.0f
#define Y_ANTENNA 150.0f
#define Z_OFFSET 50.0f
#define CONVERSION_RATE_Z 0.2f*200.0f
#define CONVERSION_RATE_Y 0.2f*200.0f
#define MAX_STEP_Y 12000U
#define MAX_STEP_Z 8000U



void convert_to_global(float weed_y, float weed_z,float global_cordinate[2])
{

	global_cordinate[0] = weed_z * sinf(TILT_ANGLE) - weed_y * cosf(TILT_ANGLE);
	global_cordinate[1] = weed_z * cosf(TILT_ANGLE) + weed_y * sinf(TILT_ANGLE);
}

bool convert_to_step(float weed_y, float weed_z, uint16_t global_step[2])
{
	float global_cordinate[2];
	convert_to_global(weed_y, weed_z, global_cordinate);
	float y_steps = (global_cordinate[0] - Y_ANTENNA) * CONVERSION_RATE_Y;
	float z_steps = (global_cordinate[1] - Z_ANTENNA + Z_OFFSET) * CONVERSION_RATE_Z;
	if(y_steps < 0 || y_steps > MAX_STEP_Y || !isfinite(y_steps) || z_steps < 0 || z_steps > MAX_STEP_Z || !isfinite(z_steps))
	{
		return false;
	}
	global_step[0] = (uint16_t)lroundf(y_steps);
	global_step[1] = (uint16_t)lroundf(z_steps);
	return true;


}
