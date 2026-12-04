/*
 * comm.h
 *
 *  Created on: 2026年10月28日
 *      Author: fan9ya
 */

#ifndef INC_COMM_H_
#define INC_COMM_H_

#include "string.h"
#include "stdarg.h"
#include "stdio.h"
#include "usart.h"

//extern UART_HandleTypeDef huart2;
#define PINGPONG_TX_LEN 64
#define RING_BUF_LEN 32
extern uint8_t tx_buf0[PINGPONG_TX_LEN];
extern uint8_t tx_buf1[PINGPONG_TX_LEN];

typedef struct
{
	float ia_act;
	float ib_act;
	float ia_est;
	float ib_est;
	float pll_theta;
	float open_theta;
	float smo_omega;
}VofaFrame_t;

extern VofaFrame_t ring_buf[RING_BUF_LEN];
extern volatile uint16_t ring_wr_ptr;
typedef enum
{
	TX_IDLE,
	TX_SEND_BUF0,
	TX_SEND_BUF1
}PINGPONG_STATE_t;

extern PINGPONG_STATE_t tx_state;

extern uint8_t rx_byte;
extern uint8_t rx_flag;


void UART_DMA_PingPong_Send(uint8_t *data, uint16_t len);
void UART_RX_Init(void);

#endif /* INC_COMM_H_ */
