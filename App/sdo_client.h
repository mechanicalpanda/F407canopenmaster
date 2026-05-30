/**
 * sdo_client.h — SDO 读写封装
 */
#ifndef SDO_CLIENT_H
#define SDO_CLIENT_H

#include <stdint.h>

/* SDO 读操作，返回 0=成功，负值=失败 */
int SDO_Read_U8 (uint8_t nodeId, uint16_t index, uint8_t subidx, uint8_t  *val);
int SDO_Read_U16(uint8_t nodeId, uint16_t index, uint8_t subidx, uint16_t *val);
int SDO_Read_U32(uint8_t nodeId, uint16_t index, uint8_t subidx, uint32_t *val);
int SDO_Read_I32(uint8_t nodeId, uint16_t index, uint8_t subidx, int32_t  *val);

/* SDO 写操作，返回 0=成功，负值=失败 */
int SDO_Write_U8 (uint8_t nodeId, uint16_t index, uint8_t subidx, uint8_t  val);
int SDO_Write_U16(uint8_t nodeId, uint16_t index, uint8_t subidx, uint16_t val);
int SDO_Write_U32(uint8_t nodeId, uint16_t index, uint8_t subidx, uint32_t val);
int SDO_Write_I32(uint8_t nodeId, uint16_t index, uint8_t subidx, int32_t  val);

#endif
