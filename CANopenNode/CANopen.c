/**
 * Minimal CANopen.c — SDO client + NMT master + EM only.
 */
#include "CANopen.h"

#ifdef CO_MULTIPLE_OD
#define CO_GET_CO(obj)       co->obj
#define CO_GET_CNT(obj)      co->config->CNT_##obj
#define OD_GET(entry, index) co->config->ENTRY_##entry
#else
#include "OD.h"
#define CO_GET_CO(obj)       ((uint16_t)(CO_##obj))
#define CO_GET_CNT(obj)      (uint8_t)(OD_CNT_##obj)
#define OD_GET(entry, index) OD_ENTRY_##entry

#if OD_CNT_NMT != 1
#error OD_CNT_NMT from OD.h not correct!
#endif
#if !defined OD_CNT_HB_CONS
#define OD_CNT_HB_CONS 0
#define OD_CNT_ARR_1016 0
#define OD_ENTRY_H1016 NULL
#endif
#if OD_CNT_HB_PROD != 1
#error OD_CNT_HB_PROD from OD.h not correct!
#endif
#if OD_CNT_EM != 1
#error OD_CNT_EM from OD.h not correct!
#endif
#if !defined OD_CNT_SDO_SRV
#define OD_CNT_SDO_SRV 0
#define OD_ENTRY_H1200 NULL
#elif OD_CNT_SDO_SRV < 0 || OD_CNT_SDO_SRV > 128
#error OD_CNT_SDO_SRV from OD.h not correct!
#endif
#if ((CO_CONFIG_SDO_CLI)&CO_CONFIG_SDO_CLI_ENABLE) != 0
#if !defined OD_CNT_SDO_CLI
#define OD_CNT_SDO_CLI 0
#define OD_ENTRY_H1280 NULL
#elif OD_CNT_SDO_CLI < 0 || OD_CNT_SDO_CLI > 128
#error OD_CNT_SDO_CLI from OD.h not correct!
#endif
#else
#define OD_CNT_SDO_CLI 0
#define OD_ENTRY_H1280 NULL
#endif

#define CO_RX_CNT_NMT_SLV 1
#define CO_RX_CNT_HB_CONS OD_CNT_ARR_1016
#define CO_TX_CNT_NMT_MST 1
#define CO_TX_CNT_HB_PROD 1
#define CO_RX_CNT_EM_CONS 0
#define CO_TX_CNT_EM_PROD 1

#define CO_RX_IDX_NMT_SLV  0U
#define CO_RX_IDX_HB_CONS  (CO_RX_IDX_NMT_SLV + CO_RX_CNT_NMT_SLV)
#define CO_RX_IDX_EM_CONS  (CO_RX_IDX_HB_CONS + CO_RX_CNT_HB_CONS)
#define CO_RX_IDX_SDO_SRV  (CO_RX_IDX_EM_CONS + 1U)
#define CO_RX_IDX_SDO_CLI  (CO_RX_IDX_SDO_SRV + OD_CNT_SDO_SRV)
#define CO_CNT_ALL_RX_MSGS (CO_RX_IDX_SDO_CLI + OD_CNT_SDO_CLI)

#define CO_TX_IDX_NMT_MST  0U
#define CO_TX_IDX_EM_PROD  1U
#define CO_TX_IDX_SDO_SRV  (CO_TX_IDX_EM_PROD + 1U)
#define CO_TX_IDX_SDO_CLI  (CO_TX_IDX_SDO_SRV + OD_CNT_SDO_SRV)
#define CO_TX_IDX_HB_PROD  (CO_TX_IDX_SDO_CLI + OD_CNT_SDO_CLI)
#define CO_CNT_ALL_TX_MSGS (CO_TX_IDX_HB_PROD + 1U)
#endif

#ifndef CO_USE_GLOBALS
#include <stdlib.h>
#define CO_alloc(num, size) calloc((num), (size))
#define CO_free(ptr)        free((ptr))
#define CO_alloc_break_on_fail(var, num, size) \
    { var = CO_alloc((num), (size)); if ((var) != NULL) { mem += (size)*(num); } else { break; } }
#ifdef CO_MULTIPLE_OD
#define ON_MULTI_OD(s) s
#else
#define ON_MULTI_OD(s)
#endif

CO_t* CO_new(CO_config_t* config, uint32_t* heapMemoryUsed) {
    CO_t* co = NULL; CO_t* coFinal = NULL; uint32_t mem = 0;
    do {
        (void)config;
        CO_alloc_break_on_fail(co, 1U, sizeof(*co));
        if (CO_GET_CNT(NMT) == 1U)
            CO_alloc_break_on_fail(co->NMT, 1, sizeof(*co->NMT));
        if (CO_GET_CNT(HB_CONS) == 1U) {
            CO_alloc_break_on_fail(co->HBcons, 1, sizeof(*co->HBcons));
            CO_alloc_break_on_fail(co->HBconsNode, CO_GET_CNT(ARR_1016), sizeof(*co->HBconsNode));
        }
        if (CO_GET_CNT(EM) == 1U) {
            CO_alloc_break_on_fail(co->em, 1, sizeof(*co->em));
            CO_alloc_break_on_fail(co->em_fifo, 9, sizeof(*co->em_fifo));
        }
        if (CO_GET_CNT(SDO_SRV) > 0U)
            CO_alloc_break_on_fail(co->SDOserver, CO_GET_CNT(SDO_SRV), sizeof(*co->SDOserver));
#if ((CO_CONFIG_SDO_CLI)&CO_CONFIG_SDO_CLI_ENABLE) != 0
        if (CO_GET_CNT(SDO_CLI) > 0U)
            CO_alloc_break_on_fail(co->SDOclient, CO_GET_CNT(SDO_CLI), sizeof(*co->SDOclient));
#endif
        CO_alloc_break_on_fail(co->CANmodule, 1U, sizeof(*co->CANmodule));
        CO_alloc_break_on_fail(co->CANrx, CO_GET_CO(CNT_ALL_RX_MSGS), sizeof(*co->CANrx));
        CO_alloc_break_on_fail(co->CANtx, CO_GET_CO(CNT_ALL_TX_MSGS), sizeof(*co->CANtx));
        co->nodeIdUnconfigured = true;
        coFinal = co;
    } while (false);
    if (coFinal == NULL) CO_delete(co);
    if (heapMemoryUsed) *heapMemoryUsed = mem;
    return coFinal;
}

void CO_delete(CO_t* co) {
    if (!co) return;
    CO_CANmodule_disable(co->CANmodule);
    CO_free(co->CANtx); CO_free(co->CANrx); CO_free(co->CANmodule);
    CO_free(co->SDOserver); CO_free(co->SDOclient);
    CO_free(co->HBconsNode); CO_free(co->HBcons);
    CO_free(co->em_fifo); CO_free(co->em);
    CO_free(co->NMT); CO_free(co);
}
#endif

CO_ReturnError_t CO_CANinit(CO_t* co, void* CANptr, uint16_t bitRate) {
    if (!co) return CO_ERROR_ILLEGAL_ARGUMENT;
    co->CANmodule->CANnormal = false;
    CO_CANsetConfigurationMode(CANptr);
    return CO_CANmodule_init(co->CANmodule, CANptr, co->CANrx,
        CO_GET_CO(CNT_ALL_RX_MSGS), co->CANtx, CO_GET_CO(CNT_ALL_TX_MSGS), bitRate);
}

CO_ReturnError_t CO_CANopenInit(CO_t* co, CO_NMT_t* NMT, CO_EM_t* em, OD_t* od,
    OD_entry_t* OD_statusBits, uint16_t NMTcontrol, uint16_t firstHBTime_ms,
    uint16_t SDOserverTimeoutTime_ms, uint16_t SDOclientTimeoutTime_ms,
    bool_t SDOclientBlockTransfer, uint8_t nodeId, uint32_t* errInfo)
{
    (void)SDOclientTimeoutTime_ms; (void)SDOclientBlockTransfer; (void)OD_statusBits;
    CO_ReturnError_t err;
    if (!co || nodeId < 1 || nodeId > 127) return CO_ERROR_ILLEGAL_ARGUMENT;
    co->nodeIdUnconfigured = false;

#if ((CO_CONFIG_EM) != 0)
    if (CO_GET_CNT(EM) == 1U) {
        err = CO_EM_init(co->em, co->CANmodule, OD_ENTRY_H1001,
            co->em_fifo, OD_CNT_ARR_1003 + 1U,
            OD_ENTRY_H1014, CO_GET_CO(TX_IDX_EM_PROD),
            nodeId, errInfo);
        if (err) return err;
    }
#endif
    if (CO_GET_CNT(NMT) == 1U) {
        err = CO_NMT_init(co->NMT, OD_GET(H1017, OD_H1017_PRODUCER_HB_TIME),
            co->em, nodeId, NMTcontrol, firstHBTime_ms,
            co->CANmodule, CO_GET_CO(RX_IDX_NMT_SLV), CO_CAN_ID_NMT_SERVICE,
            co->CANmodule, CO_GET_CO(TX_IDX_NMT_MST), CO_CAN_ID_NMT_SERVICE,
            co->CANmodule, CO_GET_CO(TX_IDX_HB_PROD), CO_CAN_ID_HEARTBEAT + nodeId, errInfo);
        if (err) return err;
    }
    if (CO_GET_CNT(HB_CONS) == 1U) {
        err = CO_HBconsumer_init(co->HBcons, co->em, co->HBconsNode, CO_GET_CNT(ARR_1016),
            OD_GET(H1016, OD_H1016_CONSUMER_HB_TIME),
            co->CANmodule, CO_GET_CO(RX_IDX_HB_CONS), errInfo);
        if (err) return err;
    }
    if (CO_GET_CNT(SDO_SRV) > 0U) {
        OD_entry_t* p = OD_GET(H1200, OD_H1200_SDO_SERVER_1_PARAM);
        for (uint16_t i = 0; i < CO_GET_CNT(SDO_SRV); i++, p++) {
            err = CO_SDOserver_init(&co->SDOserver[i], od, p, nodeId,
                SDOserverTimeoutTime_ms, co->CANmodule, CO_GET_CO(RX_IDX_SDO_SRV)+i,
                co->CANmodule, CO_GET_CO(TX_IDX_SDO_SRV)+i, errInfo);
            if (err) return err;
        }
    }
#if ((CO_CONFIG_SDO_CLI)&CO_CONFIG_SDO_CLI_ENABLE) != 0
    if (CO_GET_CNT(SDO_CLI) > 0U) {
        OD_entry_t* p = OD_GET(H1280, OD_H1280_SDO_CLIENT_1_PARAM);
        for (uint16_t i = 0; i < CO_GET_CNT(SDO_CLI); i++, p++) {
            err = CO_SDOclient_init(&co->SDOclient[i], od, p, nodeId,
                co->CANmodule, CO_GET_CO(RX_IDX_SDO_CLI)+i,
                co->CANmodule, CO_GET_CO(TX_IDX_SDO_CLI)+i, errInfo);
            if (err) return err;
        }
    }
#endif
    return CO_ERROR_NO;
}

CO_ReturnError_t CO_CANopenInitPDO(CO_t* co, CO_EM_t* em, OD_t* od, uint8_t nodeId, uint32_t* errInfo) {
    (void)co; (void)em; (void)od; (void)nodeId; (void)errInfo;
    return CO_ERROR_NO;
}

CO_NMT_reset_cmd_t CO_process(CO_t* co, bool_t enableGateway, uint32_t timeDifference_us, uint32_t* timerNext_us) {
    (void)enableGateway;
    if (!co) return CO_RESET_NOT;
    CO_NMT_reset_cmd_t reset = CO_RESET_NOT;
    CO_NMT_internalState_t NMTstate = CO_NMT_getInternalState(co->NMT);
    bool_t NMTisPreOrOperational = (NMTstate == CO_NMT_PRE_OPERATIONAL) || (NMTstate == CO_NMT_OPERATIONAL);
    CO_CANmodule_process(co->CANmodule);
    if (co->nodeIdUnconfigured) return reset;
    if (CO_GET_CNT(HB_CONS) == 1U)
        CO_HBconsumer_process(co->HBcons, NMTisPreOrOperational, timeDifference_us, timerNext_us);
    if (CO_GET_CNT(EM) == 1U)
        CO_EM_process(co->em, NMTisPreOrOperational, timeDifference_us, timerNext_us);
    if (CO_GET_CNT(NMT) == 1U)
        reset = CO_NMT_process(co->NMT, &NMTstate, timeDifference_us, timerNext_us);
    for (uint8_t i = 0; i < CO_GET_CNT(SDO_SRV); i++)
        (void)CO_SDOserver_process(&co->SDOserver[i], NMTisPreOrOperational, timeDifference_us, timerNext_us);
    return reset;
}

bool_t CO_isLSSslaveEnabled(CO_t* co) { (void)co; return false; }
