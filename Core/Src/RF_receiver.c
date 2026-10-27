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
extern UART_HandleTypeDef huart3;


uint8_t sbus_buf[25];
volatile uint16_t channels[16];
volatile uint8_t sbus_frame_ready = 0;

void RF_receiver_init(void)
{
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2, sbus_buf, 25);
	__HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart->Instance == USART2)
	{
		if(Size == 25 && sbus_buf[0] == 0x0F && sbus_buf[24] == 0x00 && !(sbus_buf[23] & 0xF0))
		{
			channels[0]  = ((sbus_buf[1]       | sbus_buf[2]  << 8) & 0x07FF);
			channels[1]  = ((sbus_buf[2]  >> 3 | sbus_buf[3]  << 5) & 0x07FF);
			channels[2]  = ((sbus_buf[3]  >> 6 | sbus_buf[4]  << 2  | sbus_buf[5]  << 10) & 0x07FF);
			channels[3]  = ((sbus_buf[5]  >> 1 | sbus_buf[6]  << 7) & 0x07FF);
			channels[4]  = ((sbus_buf[6]  >> 4 | sbus_buf[7]  << 4) & 0x07FF);
			channels[5]  = ((sbus_buf[7]  >> 7 | sbus_buf[8]  << 1  | sbus_buf[9]  << 9) & 0x07FF);
			channels[6]  = ((sbus_buf[9]  >> 2 | sbus_buf[10] << 6) & 0x07FF);
			channels[7]  = ((sbus_buf[10] >> 5 | sbus_buf[11] << 3) & 0x07FF);

			sbus_frame_ready = 1;
		}
		HAL_UARTEx_ReceiveToIdle_DMA(&huart2, sbus_buf, 25);
		__HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
	}
}

/*
uint16_t Receive_RF_Signal(uint16_t* channels)
{
    uint8_t byte;
    uint8_t sbus_buf[25];
    char msg[256];

    uint32_t search_count = 0;

    while (search_count < 100)
    {
        // Find possible SBUS start byte
        if (HAL_UART_Receive(&huart2, &byte, 1, 10) != HAL_OK)
        {
            return 0;
        }

        search_count++;

        if (byte != 0x0F)
        {
            continue;
        }

        // Possible frame found
        sbus_buf[0] = 0x0F;

        if (HAL_UART_Receive(&huart2, &sbus_buf[1], 24, 20) != HAL_OK)
        {
            continue;
        }


        // Flag byte should not have upper 4 bits set
        if (sbus_buf[23] & 0xF0)
        {
            continue;
        }

        // End byte
        if (sbus_buf[24] != 0x00)
        {
            continue;
        }

        // Decode channels
        channels[0]  = ((sbus_buf[1]       | sbus_buf[2]  << 8) & 0x07FF);
        channels[1]  = ((sbus_buf[2]  >> 3 | sbus_buf[3]  << 5) & 0x07FF);
        channels[2]  = ((sbus_buf[3]  >> 6 | sbus_buf[4]  << 2  | sbus_buf[5]  << 10) & 0x07FF);
        channels[3]  = ((sbus_buf[5]  >> 1 | sbus_buf[6]  << 7) & 0x07FF);
        channels[4]  = ((sbus_buf[6]  >> 4 | sbus_buf[7]  << 4) & 0x07FF);
        channels[5]  = ((sbus_buf[7]  >> 7 | sbus_buf[8]  << 1  | sbus_buf[9]  << 9) & 0x07FF);
        channels[6]  = ((sbus_buf[9]  >> 2 | sbus_buf[10] << 6) & 0x07FF);
        channels[7]  = ((sbus_buf[10] >> 5 | sbus_buf[11] << 3) & 0x07FF);

        sprintf(msg,
                "CH1:%d CH2:%d CH3:%d CH4:%d CH5:%d CH6:%d CH7:%d CH8:%d\r\n",
                channels[0], channels[1], channels[2], channels[3],
                channels[4], channels[5], channels[6], channels[7]);

        HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 100);
        return 1;
    }
    return 0;

}*/

