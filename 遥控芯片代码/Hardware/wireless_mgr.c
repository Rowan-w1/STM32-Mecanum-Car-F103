#include "wireless_mgr.h"
#include "NRF24L01.h"

static uint8_t sendSuccessCnt = 0;
static uint8_t sendFailedCnt = 0;
static uint8_t receiveSuccessCnt = 0;
static uint8_t receiveFailedCnt = 0;
static uint8_t lastSendFlag = 0;
static uint8_t lastReceiveFlag = 0;

void Wireless_Init(void)
{
    NRF24L01_Init();
}

uint8_t Wireless_Send(void)
{
    lastSendFlag = NRF24L01_Send();
    if (lastSendFlag == 1)
        sendSuccessCnt++;
    else
        sendFailedCnt++;
    return lastSendFlag;
}

uint8_t Wireless_Receive(void)
{
    lastReceiveFlag = NRF24L01_Receive();
    if (lastReceiveFlag == 1)
        receiveSuccessCnt++;
    else if (lastReceiveFlag != 0)
        receiveFailedCnt++;
    return lastReceiveFlag;
}

uint8_t Wireless_GetSendSuccessCount(void)   { return sendSuccessCnt; }
uint8_t Wireless_GetSendFailedCount(void)    { return sendFailedCnt; }
uint8_t Wireless_GetReceiveSuccessCount(void){ return receiveSuccessCnt; }
uint8_t Wireless_GetReceiveFailedCount(void) { return receiveFailedCnt; }
uint8_t Wireless_GetLastSendFlag(void)       { return lastSendFlag; }
uint8_t Wireless_GetLastReceiveFlag(void)    { return lastReceiveFlag; }
