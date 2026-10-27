/*
 * uart_handler.h
 *
 *  Created on: Jun 23, 2026
 *      Author: amir_
 */

#ifndef INC_UART_HANDLER_H_
#define INC_UART_HANDLER_H_

#include <main.h>
#include "robot_state.h"
#include <stdint.h>

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);



#endif /* INC_UART_HANDLER_H_ */
