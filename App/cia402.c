/**
 * cia402.c — CiA 402 驱动控制实现
 */
#include "cia402.h"
#include "sdo_client.h"
#include "canopen_task.h"
#include "cmsis_os2.h"

int CIA402_Init(uint8_t nodeId) {
    int ret;
    /* 设置速度模式 */
    ret = CIA402_SetMode(nodeId, MODE_PROFILE_VELOCITY);
    if (ret != 0) {
        UART_Printf("SetMode failed: %d\r\n", ret);
        return ret;
    }
    return 0;
}

int CIA402_ReadStatus(uint8_t nodeId, uint16_t *status) {
    return SDO_Read_U16(nodeId, 0x6041, 0, status);
}

int CIA402_Enable(uint8_t nodeId) {
    int ret;

    /* Step 1: Shutdown → 6040 = 0x06 */
    ret = SDO_Write_U16(nodeId, 0x6040, 0, 0x0006);
    if (ret != 0) return -1;
    osDelay(50);

    /* Step 2: Switch On → 6040 = 0x07 */
    ret = SDO_Write_U16(nodeId, 0x6040, 0, 0x0007);
    if (ret != 0) return -2;
    osDelay(50);

    /* Step 3: Enable Operation → 6040 = 0x0F */
    ret = SDO_Write_U16(nodeId, 0x6040, 0, 0x000F);
    if (ret != 0) return -3;
    osDelay(50);

    return 0;
}

int CIA402_Disable(uint8_t nodeId) {
    /* Shutdown */
    return SDO_Write_U16(nodeId, 0x6040, 0, 0x0006);
}

int CIA402_SetVelocity(uint8_t nodeId, int32_t speed) {
    return SDO_Write_I32(nodeId, 0x60FF, 0, speed);
}

int CIA402_SetMode(uint8_t nodeId, int8_t mode) {
    return SDO_Write_U8(nodeId, 0x6060, 0, (uint8_t)mode);
}
