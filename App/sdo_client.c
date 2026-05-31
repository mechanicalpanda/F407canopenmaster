#include "sdo_client.h"
#include "CANopen.h"
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include <string.h>

#define SDO_TIMEOUT_MS 2000

extern CO_t *CO;

static void SDO_ServiceStack(uint32_t diff_us) {
    uint32_t timerNext = 0;
    if (CO != NULL) {
        CO_process(CO, false, diff_us, &timerNext);
    }
}

static int SDO_Read(uint8_t nodeId, uint16_t index, uint8_t subidx,
                    void *buf, size_t bufSize, size_t *readSize) {
    CO_SDO_abortCode_t abortCode = CO_SDO_AB_NONE;
    CO_SDO_return_t ret;
    size_t sizeInd = 0, sizeTrans = 0;
    uint32_t startTick = HAL_GetTick();
    uint32_t lastTick = startTick;

    if (CO == NULL || CO->SDOclient == NULL) return -1;

    CO_SDOclientClose(CO->SDOclient);
    ret = CO_SDOclient_setup(CO->SDOclient, 0x600 + nodeId, 0x580 + nodeId, nodeId);
    if (ret != CO_SDO_RT_ok_communicationEnd) {
        CO_SDOclientClose(CO->SDOclient);
        return -2;
    }

    ret = CO_SDOclientUploadInitiate(CO->SDOclient, index, subidx, SDO_TIMEOUT_MS, false);
    if (ret != CO_SDO_RT_ok_communicationEnd) {
        CO_SDOclientClose(CO->SDOclient);
        return -2;
    }

    while (1) {
        uint32_t now = HAL_GetTick();
        uint32_t diff_us = (now - lastTick) * 1000U;
        if (diff_us == 0U) diff_us = 100U;
        lastTick = now;
        SDO_ServiceStack(diff_us);

        ret = CO_SDOclientUpload(CO->SDOclient, diff_us, false,
                                 &abortCode, &sizeInd, &sizeTrans, NULL);
        if (ret == CO_SDO_RT_ok_communicationEnd) {
            if (sizeTrans > 0U) {
                *readSize = CO_SDOclientUploadBufRead(
                    CO->SDOclient, (uint8_t*)buf,
                    sizeTrans < bufSize ? sizeTrans : bufSize);
            }
            CO_SDOclientClose(CO->SDOclient);
            return 0;
        }
        if (ret < 0) {
            CO_SDOclientClose(CO->SDOclient);
            return -3;
        }
        if ((HAL_GetTick() - startTick) >= SDO_TIMEOUT_MS) {
            abortCode = CO_SDO_AB_TIMEOUT;
            (void)CO_SDOclientUpload(CO->SDOclient, diff_us, true,
                                     &abortCode, &sizeInd, &sizeTrans, NULL);
            CO_SDOclientClose(CO->SDOclient);
            return -4;
        }
        osDelay(1);
    }
}

static int SDO_Write(uint8_t nodeId, uint16_t index, uint8_t subidx,
                     const void *data, size_t dataSize) {
    CO_SDO_abortCode_t abortCode = CO_SDO_AB_NONE;
    CO_SDO_return_t ret;
    size_t sizeTrans = 0;
    uint32_t startTick = HAL_GetTick();
    uint32_t lastTick = startTick;

    if (CO == NULL || CO->SDOclient == NULL) return -1;

    CO_SDOclientClose(CO->SDOclient);
    ret = CO_SDOclient_setup(CO->SDOclient, 0x600 + nodeId, 0x580 + nodeId, nodeId);
    if (ret != CO_SDO_RT_ok_communicationEnd) {
        CO_SDOclientClose(CO->SDOclient);
        return -2;
    }

    ret = CO_SDOclientDownloadInitiate(CO->SDOclient, index, subidx, dataSize, SDO_TIMEOUT_MS, false);
    if (ret != CO_SDO_RT_ok_communicationEnd) {
        CO_SDOclientClose(CO->SDOclient);
        return -2;
    }

    CO_fifo_write(&CO->SDOclient->bufFifo, (const uint8_t*)data, dataSize, NULL);

    while (1) {
        uint32_t now = HAL_GetTick();
        uint32_t diff_us = (now - lastTick) * 1000U;
        if (diff_us == 0U) diff_us = 100U;
        lastTick = now;
        SDO_ServiceStack(diff_us);

        ret = CO_SDOclientDownload(CO->SDOclient, diff_us, false, false,
                                   &abortCode, &sizeTrans, NULL);
        if (ret == CO_SDO_RT_ok_communicationEnd) {
            CO_SDOclientClose(CO->SDOclient);
            return 0;
        }
        if (ret < 0) {
            CO_SDOclientClose(CO->SDOclient);
            return -3;
        }
        if ((HAL_GetTick() - startTick) >= SDO_TIMEOUT_MS) {
            abortCode = CO_SDO_AB_TIMEOUT;
            (void)CO_SDOclientDownload(CO->SDOclient, diff_us, true, false,
                                       &abortCode, &sizeTrans, NULL);
            CO_SDOclientClose(CO->SDOclient);
            return -4;
        }
        osDelay(1);
    }
}

int SDO_Read_U8 (uint8_t nodeId, uint16_t index, uint8_t subidx, uint8_t  *val) {
    size_t sz = 1; return SDO_Read(nodeId, index, subidx, val, 1, &sz);
}
int SDO_Read_U16(uint8_t nodeId, uint16_t index, uint8_t subidx, uint16_t *val) {
    size_t sz = 2; return SDO_Read(nodeId, index, subidx, val, 2, &sz);
}
int SDO_Read_U32(uint8_t nodeId, uint16_t index, uint8_t subidx, uint32_t *val) {
    size_t sz = 4; return SDO_Read(nodeId, index, subidx, val, 4, &sz);
}
int SDO_Read_I32(uint8_t nodeId, uint16_t index, uint8_t subidx, int32_t  *val) {
    size_t sz = 4; return SDO_Read(nodeId, index, subidx, val, 4, &sz);
}

int SDO_Write_U8 (uint8_t nodeId, uint16_t index, uint8_t subidx, uint8_t  val) { return SDO_Write(nodeId, index, subidx, &val, 1); }
int SDO_Write_U16(uint8_t nodeId, uint16_t index, uint8_t subidx, uint16_t val) { return SDO_Write(nodeId, index, subidx, &val, 2); }
int SDO_Write_U32(uint8_t nodeId, uint16_t index, uint8_t subidx, uint32_t val) { return SDO_Write(nodeId, index, subidx, &val, 4); }
int SDO_Write_I32(uint8_t nodeId, uint16_t index, uint8_t subidx, int32_t  val) { return SDO_Write(nodeId, index, subidx, &val, 4); }
