/*
 * RF_receiver.c
 *
 *  Created on: Jun 24, 2026
 *      Author: amir_
 */

#include "RF_receiver.h"
#include <string.h>
#include <stdio.h>
extern UART_HandleTypeDef huart2;


uint8_t sbus_buf[25];
volatile uint16_t channels[16];
volatile uint8_t sbus_frame_ready = 0;

void RF_receiver_init(void)
{
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2, sbus_buf, 25);
	__HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
}


void RF_signal_process(const uint8_t* raw_RF, uint16_t Size)
{
	if(Size == 25 && sbus_buf[0] == 0x0F && sbus_buf[24] == 0x00 && !(sbus_buf[23] & 0xF0))
			{
				channels[0]  = ((raw_RF[1]       | raw_RF[2]  << 8) & 0x07FF);
				channels[1]  = ((raw_RF[2]  >> 3 | raw_RF[3]  << 5) & 0x07FF);
				channels[2]  = ((raw_RF[3]  >> 6 | raw_RF[4]  << 2  | raw_RF[5]  << 10) & 0x07FF);
				channels[3]  = ((raw_RF[5]  >> 1 | raw_RF[6]  << 7) & 0x07FF);
				channels[4]  = ((raw_RF[6]  >> 4 | raw_RF[7]  << 4) & 0x07FF);
				channels[5]  = ((raw_RF[7]  >> 7 | raw_RF[8]  << 1  | raw_RF[9]  << 9) & 0x07FF);
				channels[6]  = ((raw_RF[9]  >> 2 | raw_RF[10] << 6) & 0x07FF);
				channels[7]  = ((raw_RF[10] >> 5 | raw_RF[11] << 3) & 0x07FF);

				sbus_frame_ready = 1;
			}
			RF_receiver_init();
}


