/**
 * sdo_client.c — SDO 读写封装，基于 CANopenNode CO_SDOclient。
 */
#include "sdo_client.h"
#include "CANopen.h"
#include <string.h>

/* 超时时间 */
#define SDO_TIMEOUT_MS  1000

/* 外部 CANopenNode 全局对象 */
extern CO_t *CO;

/* ── SDO 读（通用）── */
static int SDO_Read(uint8_t nodeId, uint16_t index, uint8_t subidx,
                    void *buf, size_t bufSize, size_t *readSize) {
    CO_SDO_abortCode_t abortCode;
    size_t sizeInd = 0, sizeTrans = 0;
    uint32_t startTick = HAL_GetTick();
    uint32_t lastTick = startTick;

    if (CO == NULL || CO->SDOclient == NULL) return -1;

    /* 配置 SDO 通道 */
    CO_SDOclient_setup(CO->SDOclient, 0x600 + nodeId, 0x580 + nodeId, nodeId);

    /* 发起上传 */
    CO_SDO_return_t ret = CO_SDOclientUploadInitiate(
        CO->SDOclient, index, subidx, SDO_TIMEOUT_MS, false);
    if (ret != CO_SDO_RT_ok_communicationEnd) return -2;

    while (1) {
        uint32_t now = HAL_GetTick();
        uint32_t diff_us = (now - lastTick) * 1000;
        if (diff_us == 0) diff_us = 100;
        lastTick = now;

        ret = CO_SDOclientUpload(CO->SDOclient, diff_us, false,
                                 &abortCode, &sizeInd, &sizeTrans, NULL);
        if (ret == CO_SDO_RT_ok_communicationEnd) {
            if (sizeTrans > 0) {
                bool_t eof;
                *readSize = CO_SDOclientUploadBufRead(
                    CO->SDOclient, (uint8_t*)buf,
                    sizeTrans < bufSize ? sizeTrans : bufSize);
            }
            return 0;
        }
        if (ret < 0) return -3;
        if ((HAL_GetTick() - startTick) >= SDO_TIMEOUT_MS) return -4;
    }
}

/* ── SDO 写（通用）── */
static int SDO_Write(uint8_t nodeId, uint16_t index, uint8_t subidx,
                     const void *data, size_t dataSize) {
    CO_SDO_abortCode_t abortCode;
    size_t sizeTrans = 0;
    uint32_t startTick = HAL_GetTick();
    uint32_t lastTick = startTick;

    if (CO == NULL || CO->SDOclient == NULL) return -1;

    CO_SDOclient_setup(CO->SDOclient, 0x600 + nodeId, 0x580 + nodeId, nodeId);

    CO_SDO_return_t ret = CO_SDOclientDownloadInitiate(
        CO->SDOclient, index, subidx, dataSize, SDO_TIMEOUT_MS, false);
    if (ret != CO_SDO_RT_ok_communicationEnd) return -2;

    /* 写入数据到 FIFO */
    CO_fifo_write(&CO->SDOclient->bufFifo, (const uint8_t*)data, dataSize, NULL);

    while (1) {
        uint32_t now = HAL_GetTick();
        uint32_t diff_us = (now - lastTick) * 1000;
        if (diff_us == 0) diff_us = 100;
        lastTick = now;

        ret = CO_SDOclientDownload(CO->SDOclient, diff_us, false, false,
                                   &abortCode, &sizeTrans, NULL);
        if (ret == CO_SDO_RT_ok_communicationEnd) return 0;
        if (ret < 0) return -3;
        if ((HAL_GetTick() - startTick) >= SDO_TIMEOUT_MS) return -4;
    }
}

/* ── 类型特化 ── */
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
