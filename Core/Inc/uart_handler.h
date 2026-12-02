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

#define UART_DMA_SIZE 256U
#define COMMAND_SIZE 96U
#define COMMAND_SLOT 8U

extern uint8_t command_dma_buffer[UART_DMA_SIZE];

void UART_CollectByte(uint8_t byte);
void status_receiver_init();
void ProcessCommand();
static void InterpretCommand(const char *command_buffer);



#endif /* INC_UART_HANDLER_H_ */
