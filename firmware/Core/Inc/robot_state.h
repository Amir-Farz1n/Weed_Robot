/*
 * robot_state.h
 *
 *  Created on: Jun 23, 2026
 *      Author: amir_
 */

#ifndef INC_ROBOT_STATE_H_
#define INC_ROBOT_STATE_H_

typedef enum
{
    STATE_WAITING,
    STATE_SCANNING,
    STATE_DETECTED,
	STATE_ACTUATING,
    STATE_TREATING,

} RobotState;

typedef enum
{
	WEED_NONE,
    WEED_D,
	WEED_B
} WeedType;
extern volatile RobotState robot_state;
extern volatile uint8_t new_command_received;

#endif /* INC_ROBOT_STATE_H_ */
