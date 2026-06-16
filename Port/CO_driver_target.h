/*
 * Device and application specific definitions for CANopenNode.
 * STM32F407 (Cortex-M4, little endian) + FreeRTOS
 */
#ifndef CO_DRIVER_TARGET_H
#define CO_DRIVER_TARGET_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CO_LITTLE_ENDIAN
#define CO_SWAP_16(x) x
#define CO_SWAP_32(x) x
#define CO_SWAP_64(x) x

typedef uint_fast8_t bool_t;
typedef float float32_t;
typedef double float64_t;

#define CO_CANrxMsg_readIdent(msg)  ((uint16_t)(((CO_CANrxMsg_t*)(msg))->ident))
#define CO_CANrxMsg_readDLC(msg)    (((CO_CANrxMsg_t*)(msg))->DLC)
#define CO_CANrxMsg_readData(msg)   (((CO_CANrxMsg_t*)(msg))->data)

typedef struct {
    uint16_t ident;
    uint16_t mask;
    void* object;
    void (*CANrx_callback)(void* object, void* message);
} CO_CANrx_t;

typedef struct {
    uint32_t ident;
    uint8_t DLC;
    uint8_t data[8];
    volatile bool_t bufferFull;
    volatile bool_t syncFlag;
} CO_CANtx_t;

typedef struct {
    void* CANptr;
    CO_CANrx_t* rxArray;
    uint16_t rxSize;
    CO_CANtx_t* txArray;
    uint16_t txSize;
    uint16_t CANerrorStatus;
    volatile bool_t CANnormal;
    volatile bool_t useCANrxFilters;
    volatile bool_t bufferInhibitFlag;
    volatile bool_t firstCANtxMessage;
    volatile uint16_t CANtxCount;
    uint32_t errOld;
} CO_CANmodule_t;

typedef struct {
    void* addr;
    size_t len;
    uint8_t subIndexOD;
    uint8_t attr;
    void* addrNV;
} CO_storage_entry_t;

typedef struct {
    uint32_t ident;
    uint8_t DLC;
    uint8_t data[8];
} CO_CANrxMsg_t;

#define CO_LOCK_CAN_SEND(CAN_MODULE)
#define CO_UNLOCK_CAN_SEND(CAN_MODULE)
#define CO_LOCK_EMCY(CAN_MODULE)
#define CO_UNLOCK_EMCY(CAN_MODULE)
#define CO_LOCK_OD(CAN_MODULE)
#define CO_UNLOCK_OD(CAN_MODULE)

#define CO_MemoryBarrier()
#define CO_FLAG_READ(rxNew) ((rxNew) != NULL)
#define CO_FLAG_SET(rxNew)  { CO_MemoryBarrier(); rxNew = (void*)1L; }
#define CO_FLAG_CLEAR(rxNew){ CO_MemoryBarrier(); rxNew = NULL; }

#ifdef __cplusplus
}
#endif

#define CO_CONFIG_GLOBAL_FLAG_CALLBACK_PRE 0
#define CO_CONFIG_GLOBAL_FLAG_TIMERNEXT    0

#define CO_CONFIG_NMT \
    (CO_CONFIG_NMT_MASTER)

#define CO_CONFIG_EM \
    (CO_CONFIG_EM_PRODUCER)

#define CO_CONFIG_SDO_SRV \
    (CO_CONFIG_SDO_SRV_SEGMENTED)

#define CO_CONFIG_SDO_CLI \
    (CO_CONFIG_SDO_CLI_ENABLE | CO_CONFIG_SDO_CLI_SEGMENTED)

#define CO_CONFIG_FIFO \
    (CO_CONFIG_FIFO_ENABLE)

#define CO_CONFIG_CRC16 0

#define CO_CONFIG_HB_CONS \
    (CO_CONFIG_HB_CONS_ENABLE | CO_CONFIG_HB_CONS_CALLBACK_MULTI)
#define CO_CONFIG_SYNC 0
#define CO_CONFIG_PDO 0
#define CO_CONFIG_TIME 0
#define CO_CONFIG_STORAGE 0
#define CO_CONFIG_NODE_GUARDING 0
#define CO_CONFIG_LEDS 0
#define CO_CONFIG_GFC 0
#define CO_CONFIG_SRDO 0
#define CO_CONFIG_LSS 0
#define CO_CONFIG_GTW 0
#define CO_CONFIG_TRACE 0
#endif /* CO_DRIVER_TARGET_H */
