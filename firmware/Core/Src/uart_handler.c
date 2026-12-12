/*
 * uart_handler.c
 *
 *  Created on: Jun 23, 2026
 *      Author: amir_
 */

#include "uart_handler.h"
#include <string.h>
#include <stdio.h>


extern UART_HandleTypeDef huart3;

uint8_t command_dma_buffer[UART_DMA_SIZE];
volatile char command_queue[COMMAND_SLOT][COMMAND_SIZE];
static volatile uint8_t queue_write = 0;
static volatile uint8_t queue_read = 0;
static volatile uint8_t line_length = 0;


volatile RobotState robot_state = STATE_WAITING;
volatile WeedType weed_type = WEED_NONE;
volatile uint8_t new_command_received = 0;
volatile float weed_x = 0.0f;
volatile float weed_y = 0.0f;
volatile float weed_z = 0.0f;
static void InterpretCommand(const char *command_buffer);


void status_receiver_init()
{
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3,command_dma_buffer , sizeof(command_dma_buffer));
}

void UART_CollectByte(uint8_t byte)
{
	if(byte=='\r')
		return;
	else if(byte == '\n')
	{
		if(line_length == 0)
			return;
		command_queue[queue_write][line_length] = '\0';
		queue_write = (uint8_t)((queue_write+1U)% COMMAND_SLOT);
		line_length = 0;
		return;
	}
	else
	{
		command_queue[queue_write][line_length++] = (char)byte;
		return;
	}

}

void ProcessCommand()
{
	if(queue_read == queue_write)
	{
		return;
	}

	char command[COMMAND_SIZE];
	size_t i = 0;

	 while (i < sizeof(command) - 1U)
	 {
	     command[i] = command_queue[queue_read][i];
	     if (command[i] == '\0')
	     {
	         break;
	     }
	     ++i;
	 }
	 command[i] = '\0';

	queue_read = (uint8_t)((queue_read + 1U) % COMMAND_SLOT);
	InterpretCommand(command);
}

static void InterpretCommand(const char *command_buffer)
{
	if(strstr(command_buffer, "Scanning") != NULL)
	{
		robot_state = STATE_SCANNING;
		new_command_received = 1;
	}
	else if((strstr(command_buffer, "Detected") != NULL))
	{
		int x,y,z;
		char detected_weed[20];
		if(sscanf(command_buffer,"Detected %19s %d %d %d",detected_weed,&x,&y,&z)==4)
		{
			if((strstr(detected_weed, "Dandelion") != NULL))
			{
				weed_type = WEED_D;
			}
			else if((strstr(detected_weed, "Buttercup") != NULL))
			{
				weed_type = WEED_B;
			}

			weed_x = x/100.0f;
			weed_y = y/100.0f;
			weed_z = z/100.0f;

			robot_state = STATE_DETECTED;
			new_command_received = 1;
		}

	}
	else if(strstr(command_buffer, "Actuating") != NULL)
	{
		robot_state = STATE_ACTUATING;
		new_command_received = 1;
	}

	else if(strstr(command_buffer, "Treating") != NULL)
	{
	robot_state = STATE_TREATING;
	new_command_received = 1;
	}

}



