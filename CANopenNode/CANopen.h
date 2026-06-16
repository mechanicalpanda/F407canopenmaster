/**
 * Minimal CANopen.h — 只包含本项目启用的模块。
 * SDO client + NMT master + Emergency + FIFO。
 */
#ifndef CANopen_H
#define CANopen_H

#include "301/CO_driver.h"
#include "301/CO_ODinterface.h"
#include "301/CO_NMT_Heartbeat.h"
#include "301/CO_HBconsumer.h"
#include "301/CO_Emergency.h"
#include "301/CO_SDOserver.h"
#include "301/CO_SDOclient.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined CO_MULTIPLE_OD
typedef struct {
    uint8_t CNT_NMT;
    OD_entry_t* ENTRY_H1017;
    uint8_t CNT_HB_CONS;
    uint8_t CNT_ARR_1016;
    OD_entry_t* ENTRY_H1016;
    uint8_t CNT_EM;
    const OD_entry_t* ENTRY_H1001;
    OD_entry_t* ENTRY_H1014;
    OD_entry_t* ENTRY_H1015;
    uint8_t CNT_ARR_1003;
    OD_entry_t* ENTRY_H1003;
    uint8_t CNT_SDO_SRV;
    OD_entry_t* ENTRY_H1200;
    uint8_t CNT_SDO_CLI;
    OD_entry_t* ENTRY_H1280;
    uint32_t reserved[8];
} CO_config_t;
#else
typedef void CO_config_t;
#endif

typedef struct {
    bool_t nodeIdUnconfigured;
#if defined CO_MULTIPLE_OD
    CO_config_t* config;
#endif
    CO_CANmodule_t* CANmodule;
    CO_CANrx_t* CANrx;
    CO_CANtx_t* CANtx;
#if defined CO_MULTIPLE_OD
    uint16_t CNT_ALL_RX_MSGS;
    uint16_t CNT_ALL_TX_MSGS;
#endif
    CO_NMT_t* NMT;
    CO_HBconsumer_t* HBcons;
    CO_HBconsNode_t* HBconsNode;
    CO_EM_t* em;
    CO_EM_fifo_t* em_fifo;
    CO_SDOserver_t* SDOserver;
    CO_SDOclient_t* SDOclient;
} CO_t;

CO_t* CO_new(CO_config_t* config, uint32_t* heapMemoryUsed);
void CO_delete(CO_t* co);
bool_t CO_isLSSslaveEnabled(CO_t* co);
CO_ReturnError_t CO_CANinit(CO_t* co, void* CANptr, uint16_t bitRate);
CO_ReturnError_t CO_CANopenInit(CO_t* co, CO_NMT_t* NMT, CO_EM_t* em, OD_t* od,
    OD_entry_t* OD_statusBits, uint16_t NMTcontrol, uint16_t firstHBTime_ms,
    uint16_t SDOserverTimeoutTime_ms, uint16_t SDOclientTimeoutTime_ms,
    bool_t SDOclientBlockTransfer, uint8_t nodeId, uint32_t* errInfo);
CO_ReturnError_t CO_CANopenInitPDO(CO_t* co, CO_EM_t* em, OD_t* od, uint8_t nodeId, uint32_t* errInfo);
CO_NMT_reset_cmd_t CO_process(CO_t* co, bool_t enableGateway, uint32_t timeDifference_us, uint32_t* timerNext_us);

#ifdef __cplusplus
}
#endif
#endif /* CANopen_H */
