/*
 * UARTConnect.c
 *
 *  Created on: Dec 17, 2026
 *      Author: e32ks
 */

#include <UARTConnect.h>
#include <string.h>
#include <stdio.h>

void UART1_Send(char *Umsg){
	HAL_UART_Transmit(&huart1,(uint8_t*)Umsg,strlen(Umsg),100);
}
