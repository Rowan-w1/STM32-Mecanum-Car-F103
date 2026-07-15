#ifndef __WIRELESS_MGR_H
#define __WIRELESS_MGR_H

#include "stm32f10x.h"

#define WIRELESS_PAYLOAD_SIZE   32   // 与 NRF24L01 驱动的数据宽度一致

void Wireless_Init(void);
uint8_t Wireless_Send(void);
uint8_t Wireless_Receive(void);

uint8_t Wireless_GetSendSuccessCount(void);
uint8_t Wireless_GetSendFailedCount(void);
uint8_t Wireless_GetReceiveSuccessCount(void);
uint8_t Wireless_GetReceiveFailedCount(void);
uint8_t Wireless_GetLastSendFlag(void);
uint8_t Wireless_GetLastReceiveFlag(void);

extern uint8_t NRF24L01_TxPacket[WIRELESS_PAYLOAD_SIZE];
extern uint8_t NRF24L01_RxPacket[WIRELESS_PAYLOAD_SIZE];

#endif
