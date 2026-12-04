/*
 * communicate.c
 *
 *  Created on: 2026年10月27日
 *      Author: fan9ya
 */

#include "comm.h"

uint8_t tx_buf0[PINGPONG_TX_LEN];
uint8_t tx_buf1[PINGPONG_TX_LEN];

VofaFrame_t ring_buf[RING_BUF_LEN];
volatile uint16_t ring_wr_ptr = 0;

PINGPONG_STATE_t tx_state = TX_IDLE;
uint8_t rx_byte;
uint8_t rx_flag = 0;



void UART_DMA_Send_Buf(uint8_t *buf, uint16_t len)
{
	if(len == 0) return;
	HAL_UART_Transmit_DMA(&huart2,buf,len);
}

void UART_DMA_PingPong_Send(uint8_t *data, uint16_t len)
{
	if(len == 0 || len > PINGPONG_TX_LEN)
	{
		return;
	}
	switch(tx_state)
	{
	case TX_IDLE:
		memcpy(tx_buf0, data, len);
		tx_state = TX_SEND_BUF0;
		UART_DMA_Send_Buf(tx_buf0,len);
		break;
	case TX_SEND_BUF0:
		memcpy(tx_buf1, data, len);
		break;
	case TX_SEND_BUF1:
		memcpy(tx_buf0, data, len);
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef * huart)
{
//	if(huart->Instance == USART2)
//	{
//		if(tx_state == TX_SEND_BUF0)
//		{
//			tx_state = TX_SEND_BUF1;
//			UART_DMA_Send_Buf(tx_buf1, strlen((char*)tx_buf1));
//		}
//		else if(tx_state == TX_SEND_BUF1)
//		{
//			tx_state = TX_SEND_BUF0;
//			UART_DMA_Send_Buf(tx_buf0, strlen((char*)tx_buf0));
//		}
//		else
//		{
//			tx_state = TX_IDLE;
//		}
//
//	}
}

void UART_RX_Init(void)
{
	//初始化开启接收中断
	HAL_UART_Receive_IT(&huart2, &rx_byte, 1);

}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART2)
	{
		rx_flag = 1;

		//接收中断处理
		HAL_UART_Receive_IT(&huart2, &rx_byte, 1);  //开启接收中断

	}
}

void UART_DMA_Printf(char *fmt, ...)
{
	uint8_t tmp_buf[PINGPONG_TX_LEN] = {0};
	va_list ap;
	va_start(ap,fmt);
	vsnprintf((char*) tmp_buf, PINGPONG_TX_LEN, fmt, ap);
	va_end(ap);

	uint16_t len = strlen((char*) tmp_buf);
	UART_DMA_PingPong_Send(tmp_buf,len);
}
