/**
 * canopen_task.c — CANopenNode FreeRTOS 任务
 *
 * 调用 CO_process 驱动 CANopenNode 状态机。
 */
#include "CANopen.h"
#include "OD.h"
#include "canopen_task.h"
#include "sdo_client.h"
#include "cia402.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "stm32f4xx_hal.h"
#include <stdarg.h>
extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart1;

/* UART_Printf 定义在 main.c */
extern void UART_Printf(const char *fmt, ...);

/* CANopenNode 全局对象 */
CO_t *CO = NULL;

/* ── CAN 中断回调（在 stm32f4xx_it.c 中被调用）── */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANinterrupt(CO->CANmodule);
}

/* ── 初始化 CANopenNode ── */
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

    /* CO_CANopenInit 需要 OD.h 中的对象字典定义 */
    /* 这一步根据你的 OD.c/h 实现，可能需要调整 */
    uint32_t errInfo;
    err = CO_CANopenInit(CO, NULL, NULL, OD, NULL, 0, 0, 1000, 1000, false, 1, &errInfo);
    if (err != CO_ERROR_NO) {
        UART_Printf("CO_CANopenInit failed: %d\r\n", err);
        while (1);
    }

    /* 启动 CAN（CO_CANinit 中调用了 Stop，这里重新启动）*/
    CO_CANsetNormalMode(CO->CANmodule);

    UART_Printf("CANopenNode initialized, node-ID=1\r\n");
}

/* ── FreeRTOS 任务 ── */
void CANopen_Task(void *argument) {
    uint32_t timerNext = 0;

    CANopen_Init();

    UART_Printf("\r\n=== CANopen Master Ready ===\r\n\r\n");

    /* 等待网络稳定 */
    osDelay(1000);

    /* 发送 NMT 启动节点 1 */
    if (CO->NMT != NULL) {
        CO_NMT_sendCommand(CO->NMT, CO_NMT_ENTER_OPERATIONAL, 1);
        UART_Printf("NMT: Start node 1\r\n");
    }

    osDelay(500);

    /* 读取状态字 */
    {
        uint16_t status = 0;
        int ret = SDO_Read_U16(2, 0x60ff, 0, &status);
        UART_Printf("Statusword 0x60ff: 0x%04X (ret=%d)\r\n", status, ret);
    }

    while (1) {
        /* 驱动 CANopenNode 协议栈 */
        CO_process(CO, false, 1000, &timerNext);

        osDelay(1);
    }
}
