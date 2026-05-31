#include "CANopen.h"
#include "OD.h"
#include "canopen_task.h"
#include "CO_driver_STM32.h"
#include "sdo_client.h"
#include "cia402.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "stm32f4xx_hal.h"

extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart1;
extern void UART_Printf(const char *fmt, ...);

#define CANOPEN_LOCAL_NODE_ID 1U
#define CANOPEN_TARGET_NODE_ID 2U
#define CANOPEN_TARGET_VELOCITY_INDEX 0x60FFU
#define CANOPEN_TARGET_VELOCITY_SUBIDX 0U
#define CANOPEN_TARGET_VELOCITY_READ_PERIOD_MS 1000U
#define CANOPEN_TARGET_VELOCITY_WRITE_PERIOD_MS 5000U

CO_t *CO = NULL;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANinterrupt(CO->CANmodule);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANtxInterrupt(CO->CANmodule);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANtxInterrupt(CO->CANmodule);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANtxInterrupt(CO->CANmodule);
}

static void CANopen_Init(void) {
    CO_ReturnError_t err;

    CO = CO_new(NULL, NULL);
    if (CO == NULL) {
        UART_Printf("CO_new failed\r\n");
        while (1);
    }

    err = CO_CANinit(CO, &hcan2, 500);
    if (err != CO_ERROR_NO) {
        UART_Printf("CO_CANinit failed: %d\r\n", err);
        while (1);
    }

    uint32_t errInfo;
    err = CO_CANopenInit(CO, NULL, NULL, OD, NULL, 0, 0, 1000, 1000, false, CANOPEN_LOCAL_NODE_ID, &errInfo);
    if (err != CO_ERROR_NO) {
        UART_Printf("CO_CANopenInit failed: %d\r\n", err);
        while (1);
    }

    CO_CANsetNormalMode(CO->CANmodule);
    UART_Printf("CANopenNode initialized, local-ID=%u, target-ID=%u\r\n", CANOPEN_LOCAL_NODE_ID, CANOPEN_TARGET_NODE_ID);
}

void CANopen_Task(void *argument) {
    uint32_t timerNext = 0;
    uint32_t lastVelocityReadTick;
    uint32_t lastVelocityWriteTick;
    int32_t velocityCommand = 10;

    CANopen_Init();
    lastVelocityReadTick = HAL_GetTick();
    lastVelocityWriteTick = lastVelocityReadTick;

    UART_Printf("\r\n=== CANopen Master Ready ===\r\n\r\n");

    osDelay(1000);

    if (CO->NMT != NULL) {
        CO_NMT_sendCommand(CO->NMT, CO_NMT_ENTER_OPERATIONAL, CANOPEN_TARGET_NODE_ID);
        UART_Printf("NMT: Start node %u\r\n", CANOPEN_TARGET_NODE_ID);
    }

    osDelay(500);

    {
        int ret = SDO_Write_I32(CANOPEN_TARGET_NODE_ID,
                                CANOPEN_TARGET_VELOCITY_INDEX,
                                CANOPEN_TARGET_VELOCITY_SUBIDX,
                                velocityCommand);
        UART_Printf("Initial target velocity write 0x60FF: %ld (ret=%d)\r\n",
                    (long)velocityCommand, ret);
    }

    while (1) {
        uint32_t now = HAL_GetTick();
        static uint32_t lastTick = 0;
        if (lastTick == 0U) {
            lastTick = now;
        }
        uint32_t diff_us = (now - lastTick) * 1000U;
        if (diff_us == 0U) diff_us = 1000U;
        lastTick = now;

        CO_process(CO, false, diff_us, &timerNext);

        if ((now - lastVelocityWriteTick) >= CANOPEN_TARGET_VELOCITY_WRITE_PERIOD_MS) {
            int ret;

            lastVelocityWriteTick = now;
            velocityCommand = (velocityCommand == 10) ? -10 : 10;
            ret = SDO_Write_I32(CANOPEN_TARGET_NODE_ID,
                                CANOPEN_TARGET_VELOCITY_INDEX,
                                CANOPEN_TARGET_VELOCITY_SUBIDX,
                                velocityCommand);
            UART_Printf("Write target velocity 0x60FF: %ld (ret=%d)\r\n",
                        (long)velocityCommand, ret);
        }

        if ((now - lastVelocityReadTick) >= CANOPEN_TARGET_VELOCITY_READ_PERIOD_MS) {
            int32_t targetVelocity = 0;
            int ret;

            lastVelocityReadTick = now;
            ret = SDO_Read_I32(CANOPEN_TARGET_NODE_ID,
                               CANOPEN_TARGET_VELOCITY_INDEX,
                               CANOPEN_TARGET_VELOCITY_SUBIDX,
                               &targetVelocity);
            UART_Printf("Target velocity 0x60FF: %ld (ret=%d)\r\n",
                        (long)targetVelocity, ret);
        }

        osDelay(1);
    }
}
