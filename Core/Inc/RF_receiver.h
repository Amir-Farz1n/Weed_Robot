/*
 * RF_receiver.h
 *
 *  Created on: Jun 24, 2026
 *      Author: amir_
 */

#ifndef INC_RF_RECEIVER_H_
#define INC_RF_RECEIVER_H_

#include "main.h"

extern uint8_t sbus_buf[25];

uint16_t Receive_RF_Signal(uint16_t* channels );
void RF_receiver_init(void);
void RF_signal_process(const uint8_t* raw_RF, uint16_t Size);

#endif /* INC_RF_RECEIVER_H_ */
