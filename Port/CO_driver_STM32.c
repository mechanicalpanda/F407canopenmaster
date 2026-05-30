/*
 * CAN module driver for STM32F407 (bxCAN) with HAL — 500kbps.
 */
#include "CO_driver.h"
#include "stm32f4xx_hal.h"
#include <string.h>

extern UART_HandleTypeDef huart1;

static uint16_t rxErrors = 0, txErrors = 0, overflow = 0;

void CO_CANsetConfigurationMode(void* CANptr) {
    HAL_CAN_Stop((CAN_HandleTypeDef*)CANptr);
}

void CO_CANsetNormalMode(CO_CANmodule_t* CANmodule) {
    CAN_HandleTypeDef* hcan = (CAN_HandleTypeDef*)CANmodule->CANptr;
    HAL_CAN_Start(hcan);
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    CANmodule->CANnormal = true;
}

CO_ReturnError_t CO_CANmodule_init(
    CO_CANmodule_t* CANmodule, void* CANptr,
    CO_CANrx_t rxArray[], uint16_t rxSize,
    CO_CANtx_t txArray[], uint16_t txSize,
    uint16_t CANbitRate)
{
    uint16_t i;
    if (CANmodule == NULL || rxArray == NULL || txArray == NULL)
        return CO_ERROR_ILLEGAL_ARGUMENT;

    CANmodule->CANptr            = CANptr;
    CANmodule->rxArray           = rxArray;
    CANmodule->rxSize            = rxSize;
    CANmodule->txArray           = txArray;
    CANmodule->txSize            = txSize;
    CANmodule->CANerrorStatus    = 0;
    CANmodule->CANnormal         = false;
    CANmodule->useCANrxFilters   = (rxSize <= 28U) ? true : false;
    CANmodule->bufferInhibitFlag = false;
    CANmodule->firstCANtxMessage = true;
    CANmodule->CANtxCount        = 0U;
    CANmodule->errOld            = 0U;

    for (i = 0; i < rxSize; i++) {
        rxArray[i].ident   = 0U;
        rxArray[i].mask    = 0xFFFFU;
        rxArray[i].object  = NULL;
        rxArray[i].CANrx_callback = NULL;
    }
    for (i = 0; i < txSize; i++) {
        txArray[i].bufferFull = false;
    }

    /* 波特率在 CubeMX MX_CAN2_Init 中配置，这里不操作硬件 */
    (void)CANbitRate;

    return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t* CANmodule) {
    if (CANmodule != NULL)
        HAL_CAN_Stop((CAN_HandleTypeDef*)CANmodule->CANptr);
}

CO_ReturnError_t CO_CANrxBufferInit(
    CO_CANmodule_t* CANmodule, uint16_t index,
    uint16_t ident, uint16_t mask, bool_t rtr,
    void* object, void (*CANrx_callback)(void* object, void* message))
{
    CO_ReturnError_t ret = CO_ERROR_NO;
    if ((CANmodule != NULL) && (object != NULL) && (CANrx_callback != NULL) && (index < CANmodule->rxSize)) {
        CO_CANrx_t* buffer = &CANmodule->rxArray[index];
        buffer->object  = object;
        buffer->CANrx_callback = CANrx_callback;
        buffer->ident   = ident & 0x07FFU;
        if (rtr) buffer->ident |= 0x0800U;
        buffer->mask    = (mask & 0x07FFU) | 0x0800U;
    } else {
        ret = CO_ERROR_ILLEGAL_ARGUMENT;
    }
    return ret;
}

CO_CANtx_t* CO_CANtxBufferInit(
    CO_CANmodule_t* CANmodule, uint16_t index,
    uint16_t ident, bool_t rtr, uint8_t noOfBytes, bool_t syncFlag)
{
    CO_CANtx_t* buffer = NULL;
    if ((CANmodule != NULL) && (index < CANmodule->txSize)) {
        buffer = &CANmodule->txArray[index];
        buffer->ident    = ((uint32_t)ident & 0x07FFU)
                         | ((uint32_t)(noOfBytes & 0xFU) << 11U)
                         | ((uint32_t)(rtr ? 0x8000U : 0U));
        buffer->DLC      = noOfBytes;
        buffer->bufferFull = false;
        buffer->syncFlag = syncFlag;
    }
    return buffer;
}

CO_ReturnError_t CO_CANsend(CO_CANmodule_t* CANmodule, CO_CANtx_t* buffer) {
    CO_ReturnError_t err = CO_ERROR_NO;

    if (buffer->bufferFull) {
        if (!CANmodule->firstCANtxMessage)
            CANmodule->CANerrorStatus |= CO_CAN_ERRTX_OVERFLOW;
        err = CO_ERROR_TX_OVERFLOW;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    if (CANmodule->CANtxCount == 0U) {
        CANmodule->bufferInhibitFlag = buffer->syncFlag;

        CAN_HandleTypeDef* hcan = (CAN_HandleTypeDef*)CANmodule->CANptr;
        CAN_TxHeaderTypeDef txHeader;
        txHeader.StdId = buffer->ident & 0x07FFU;
        txHeader.IDE   = CAN_ID_STD;
        txHeader.RTR   = (buffer->ident & 0x8000U) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
        txHeader.DLC   = buffer->DLC;

        uint32_t txMailbox;
        if (HAL_CAN_AddTxMessage(hcan, &txHeader, buffer->data, &txMailbox) != HAL_OK) {
            buffer->bufferFull = true;
            CANmodule->CANtxCount++;
        }
    } else {
        buffer->bufferFull = true;
        CANmodule->CANtxCount++;
    }
    CO_UNLOCK_CAN_SEND(CANmodule);
    return err;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t* CANmodule) { (void)CANmodule; }

void CO_CANmodule_process(CO_CANmodule_t* CANmodule) {
    (void)CANmodule;
}

void CO_CANinterrupt(CO_CANmodule_t* CANmodule) {
    CAN_HandleTypeDef* hcan = (CAN_HandleTypeDef*)CANmodule->CANptr;

    /* 接收中断 */
    if ((hcan->Instance->RF0R & CAN_RF0R_FMP0) != 0) {
        uint8_t data[8];
        CAN_RxHeaderTypeDef rxHeader;
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, data);

        CO_CANrxMsg_t rcvMsg;
        rcvMsg.ident = rxHeader.StdId;
        rcvMsg.DLC   = rxHeader.DLC;
        memcpy(rcvMsg.data, data, 8);

        uint16_t rcvMsgIdent = (uint16_t)rxHeader.StdId;
        bool_t msgMatched = false;
        CO_CANrx_t* buffer = CANmodule->rxArray;
        uint16_t index;

        for (index = CANmodule->rxSize; index > 0U; index--) {
            if (((rcvMsgIdent ^ buffer->ident) & buffer->mask) == 0U) {
                msgMatched = true;
                break;
            }
            buffer++;
        }

        if (msgMatched && (buffer != NULL) && (buffer->CANrx_callback != NULL))
            buffer->CANrx_callback(buffer->object, (void*)&rcvMsg);
    }

    /* 发送中断 */
    if ((hcan->Instance->TSR & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)) != 0) {
        if (hcan->Instance->TSR & CAN_TSR_RQCP0) hcan->Instance->TSR |= CAN_TSR_RQCP0;
        if (hcan->Instance->TSR & CAN_TSR_RQCP1) hcan->Instance->TSR |= CAN_TSR_RQCP1;
        if (hcan->Instance->TSR & CAN_TSR_RQCP2) hcan->Instance->TSR |= CAN_TSR_RQCP2;

        CANmodule->firstCANtxMessage = false;
        CANmodule->bufferInhibitFlag = false;

        if (CANmodule->CANtxCount > 0U) {
            uint16_t i;
            CO_CANtx_t* buf = &CANmodule->txArray[0];
            for (i = CANmodule->txSize; i > 0U; i--) {
                if (buf->bufferFull) {
                    buf->bufferFull = false;
                    CANmodule->CANtxCount--;

                    CAN_TxHeaderTypeDef txHeader;
                    txHeader.StdId = buf->ident & 0x07FFU;
                    txHeader.IDE   = CAN_ID_STD;
                    txHeader.RTR   = (buf->ident & 0x8000U) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
                    txHeader.DLC   = buf->DLC;

                    uint32_t txMailbox;
                    HAL_CAN_AddTxMessage(hcan, &txHeader, buf->data, &txMailbox);
                    CANmodule->bufferInhibitFlag = buf->syncFlag;
                    break;
                }
                buf++;
            }
            if (i == 0U) CANmodule->CANtxCount = 0U;
        }
    }
}
