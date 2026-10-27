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


volatile RobotState robot_state = STATE_WAITING;
volatile WeedType weed_type = WEED_NONE;
volatile uint8_t new_command_received = 0;
volatile float weed_x = 0.0f;
volatile float weed_y = 0.0f;
volatile float weed_z = 0.0f;

uint8_t rx_byte;
char command_buffer[50];
char msg[50];
uint8_t index_1 = 0;


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART3)
	{
		command_buffer[index_1++] = rx_byte;

		if(rx_byte == '\n')
			{
			 	command_buffer[index_1] = '\0';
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
						//HAL_UART_Transmit(&huart3, (uint8_t*)"state changed to detected\r\n", 25, 100);

					}


				}
				else if(strstr(command_buffer, "Actuating") != NULL)
				{
					//HAL_UART_Transmit(&huart3, (uint8_t*)"Actuation Started\r\n", 25, 100);
					robot_state = STATE_ACTUATING;
					new_command_received = 1;
				}

				else if(strstr(command_buffer, "Treating") != NULL)
				{
					robot_state = STATE_TREATING;
					new_command_received = 1;

				}
		        index_1 = 0;
			}
		 HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
	}

}

