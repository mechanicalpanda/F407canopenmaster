/**
 * CANopenNode configuration for STM32F407, 500kbps, SDO client + NMT master.
 * 覆盖 301/CO_config.h 中的默认值。
 */
#ifndef CO_CONFIG_H
#define CO_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ── EM 常量（必须定义，否则默认值展开报错）── */
#define CO_CONFIG_EM_PRODUCER       0x01
#define CO_CONFIG_EM_CONSUMER       0x02
#define CO_CONFIG_EM_HISTORY        0x04
#define CO_CONFIG_EM_STATUS_BITS    0x08
#define CO_CONFIG_EM_PROD_INHIBIT   0x10

/* ── Emergency ── */
#define CO_CONFIG_EM                (0)

/* ── NMT Heartbeat（主站模式）── */
#define CO_CONFIG_NMT_MASTER        0x02
#define CO_CONFIG_NMT_CALLBACK_CHANGE 0x01
#define CO_CONFIG_NMT               (CO_CONFIG_NMT_MASTER)

/* ── SDO 客户端 ── */
#define CO_CONFIG_SDO_CLI_ENABLE    0x01
#define CO_CONFIG_SDO_CLI_BLOCK     0x02
#define CO_CONFIG_SDO_CLI_LOCAL     0x04
#define CO_CONFIG_SDO_CLI           (CO_CONFIG_SDO_CLI_ENABLE)
#define CO_CONFIG_SDO_CLI_BUFFER_SIZE 64

/* ── SDO 服务端 ── */
#define CO_CONFIG_SDO_SRV_ENABLE    0x01
#define CO_CONFIG_SDO_SRV           (CO_CONFIG_SDO_SRV_ENABLE)

/* ── FIFO ── */
#define CO_CONFIG_FIFO_ENABLE       0x01
#define CO_CONFIG_FIFO              (CO_CONFIG_FIFO_ENABLE)

/* ── CRC ── */
#define CO_CONFIG_CRC_ENABLE        0x01
#define CO_CONFIG_CRC               0

/* ── 全局标志 ── */
#define CO_CONFIG_GLOBAL_FLAG_CALLBACK_PRE    0
#define CO_CONFIG_GLOBAL_RT_FLAG_CALLBACK_PRE 0
#define CO_CONFIG_GLOBAL_FLAG_TIMERNEXT       0
#define CO_CONFIG_GLOBAL_FLAG_OD_DYNAMIC      0

/* ── 第一阶段暂不启用 ── */
#define CO_CONFIG_PDO               0
#define CO_CONFIG_SYNC              0
#define CO_CONFIG_TIME              0
#define CO_CONFIG_HB_CONS           0
#define CO_CONFIG_STORAGE           0
#define CO_CONFIG_LEDS              0
#define CO_CONFIG_GFC               0
#define CO_CONFIG_SRDO              0
#define CO_CONFIG_LSS               0
#define CO_CONFIG_GTW               0
#define CO_CONFIG_TRACE             0
#define CO_CONFIG_DEBUG             0
#define CO_CONFIG_NODE_GUARDING     0

#ifdef __cplusplus
}
#endif
#endif /* CO_CONFIG_H */
