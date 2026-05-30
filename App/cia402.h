/**
 * cia402.h — CiA 402 驱动控制接口
 */
#ifndef CIA402_H
#define CIA402_H

#include <stdint.h>

/* 驱动状态 */
typedef enum {
    DRV_NOT_READY          = 0x00,
    DRV_SWITCH_ON_DISABLED = 0x40,
    DRV_READY_TO_SWITCH_ON = 0x21,
    DRV_SWITCHED_ON        = 0x23,
    DRV_OPERATION_ENABLED  = 0x27,
    DRV_FAULT              = 0x08,
} DriveState_t;

/* 操作模式 */
#define MODE_PROFILE_POSITION   1
#define MODE_PROFILE_VELOCITY   3
#define MODE_HOMING             6
#define MODE_CYCLIC_SYNC_POS    8

/* 初始化驱动：设置速度模式 */
int CIA402_Init(uint8_t nodeId);

/* 读取状态字 */
int CIA402_ReadStatus(uint8_t nodeId, uint16_t *status);

/* 使能驱动（6040: 0x06 → 0x07 → 0x0F）*/
int CIA402_Enable(uint8_t nodeId);

/* 禁能驱动 */
int CIA402_Disable(uint8_t nodeId);

/* 设置目标速度（60FF）*/
int CIA402_SetVelocity(uint8_t nodeId, int32_t speed);

/* 设置操作模式（6060）*/
int CIA402_SetMode(uint8_t nodeId, int8_t mode);

#endif
