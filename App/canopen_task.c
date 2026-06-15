#include "CANopen.h"
#include "OD.h"
#include "canopen_task.h"
#include "CO_driver_STM32.h"
#include "sdo_client.h"
#include "cia402.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>
#include "stm32f4xx_hal.h"
#include "usbd_cdc_if.h"

extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart1;
extern void UART_Printf(const char *fmt, ...);

#define CANOPEN_LOCAL_NODE_ID 1U
#define CANOPEN_TARGET_NODE_ID 2U
#define CANOPEN_LOCAL_HEARTBEAT_MS 1000U
#define CANOPEN_TARGET_HEARTBEAT_TIMEOUT_MS 3000U
#define CANOPEN_TARGET_VELOCITY_INDEX 0x60FFU
#define CANOPEN_TARGET_VELOCITY_SUBIDX 0U
#define USB_CMD_LINE_MAX 96U
#define CANOPEN_FAULT_MONITOR_PERIOD_MS 500U

CO_t *CO = NULL;

typedef struct {
    uint16_t status_word;
    uint16_t error_code;
    uint8_t error_register;
    uint8_t error_history_count;
    uint32_t latest_error;
} CANopenFaultStatus_t;

static uint8_t fault_monitor_had_fault = 0U;
static uint16_t fault_monitor_last_status = 0U;
static uint16_t fault_monitor_last_error_code = 0U;
static uint8_t fault_monitor_last_error_register = 0U;
static uint32_t fault_monitor_last_error = 0U;

static void CANopen_HeartbeatTimeoutCallback(uint8_t nodeId, uint8_t idx, void *object) {
    (void)object;
    UART_Printf("CANopen heartbeat timeout: node=%u idx=%u timeout=%ums\r\n",
                nodeId, idx, CANOPEN_TARGET_HEARTBEAT_TIMEOUT_MS);
}

static uint8_t ascii_toupper(uint8_t c) {
    if (c >= 'a' && c <= 'z') {
        return (uint8_t)(c - ('a' - 'A'));
    }
    return c;
}

static char *skip_spaces(char *s) {
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    return s;
}

static void trim_right(char *s) {
    size_t len = strlen(s);
    while (len > 0U && (s[len - 1U] == ' ' || s[len - 1U] == '\t')) {
        s[--len] = '\0';
    }
}

static void str_to_upper(char *s) {
    while (*s != '\0') {
        *s = (char)ascii_toupper((uint8_t)*s);
        s++;
    }
}

static uint8_t parse_u32_arg(char **args, uint32_t *value) {
    char *end = NULL;
    unsigned long parsed;

    *args = skip_spaces(*args);
    if (**args == '\0') {
        return 0U;
    }

    parsed = strtoul(*args, &end, 0);
    if (end == *args) {
        return 0U;
    }

    *value = (uint32_t)parsed;
    *args = end;
    return 1U;
}

static uint8_t parse_i32_arg(char **args, int32_t *value) {
    char *end = NULL;
    long parsed;

    *args = skip_spaces(*args);
    if (**args == '\0') {
        return 0U;
    }

    parsed = strtol(*args, &end, 0);
    if (end == *args) {
        return 0U;
    }

    *value = (int32_t)parsed;
    *args = end;
    return 1U;
}

static uint8_t parse_word_arg(char **args, char *word, uint8_t word_size) {
    uint8_t n = 0U;

    *args = skip_spaces(*args);
    while (**args != '\0' && **args != ' ' && **args != '\t') {
        if (n < (uint8_t)(word_size - 1U)) {
            word[n++] = (char)ascii_toupper((uint8_t)**args);
        }
        (*args)++;
    }
    word[n] = '\0';

    return n > 0U;
}

static void USB_Printf(const char *fmt, ...) {
    char buf[160];
    va_list args;
    int len;

    va_start(args, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len < 0) {
        return;
    }
    if ((size_t)len >= sizeof(buf)) {
        len = (int)sizeof(buf) - 1;
    }
    (void)USB_CDC_Write((const uint8_t*)buf, (uint16_t)len);
}

static void USB_SendHelp(void) {
    USB_Printf("CMD:\r\n");
    USB_Printf("  VEL <i32>\r\n");
    USB_Printf("  READ\r\n");
    USB_Printf("  ENABLE | STOP | FAULTRESET | FAULT?\r\n");
    USB_Printf("  CW <u16> | MODE <i8>\r\n");
    USB_Printf("  SDOR <index> [sub]\r\n");
    USB_Printf("  SDOW <index> <i8|u8|i16|u16|i32|u32> <value> [sub]\r\n");
    USB_Printf("  NMT OP|PRE|STOP|RESETCOMM|RESETNODE\r\n");
}

static const char *CANopen_FaultNameFromEmergency(uint16_t error_code, uint8_t error_bit) {
    if (error_code == 0x2310U || error_bit == 0x30U) return "overcurrent";
    if (error_code == 0x3210U || error_bit == 0x31U) return "overvoltage";
    if (error_code == 0x3220U || error_bit == 0x32U) return "undervoltage";
    if (error_code == 0x4210U || error_bit == 0x33U) return "overtemperature";
    if (error_code == 0x7300U || error_bit == 0x34U) return "encoder";
    if (error_code == 0xFF10U || error_bit == 0x35U) return "speed_feedback";
    if (error_code == 0U) return "none";
    return "unknown";
}

static int CANopen_ReadFaultStatus(CANopenFaultStatus_t *status) {
    uint32_t value = 0U;
    int ret;

    if (status == NULL) {
        return -1;
    }

    memset(status, 0, sizeof(*status));

    ret = SDO_Read_U16(CANOPEN_TARGET_NODE_ID, 0x6041U, 0U, &status->status_word);
    if (ret != 0) return ret;

    ret = SDO_Read_U16(CANOPEN_TARGET_NODE_ID, 0x603FU, 0U, &status->error_code);
    if (ret != 0) return ret;

    ret = SDO_Read_U8(CANOPEN_TARGET_NODE_ID, 0x1001U, 0U, &status->error_register);
    if (ret != 0) return ret;

    ret = SDO_Read_U8(CANOPEN_TARGET_NODE_ID, 0x1003U, 0U, &status->error_history_count);
    if (ret != 0) return ret;

    if (status->error_history_count != 0U) {
        ret = SDO_Read_U32(CANOPEN_TARGET_NODE_ID, 0x1003U, 1U, &value);
        if (ret != 0) return ret;
        status->latest_error = value;
    }

    return 0;
}

static void CANopen_PrintFaultStatus(const char *prefix, const CANopenFaultStatus_t *status, int ret) {
    uint16_t error_code;
    uint8_t error_register;
    uint8_t error_bit;
    const char *name;

    if (ret != 0 || status == NULL) {
        USB_Printf("%s node=%u read failed ret=%d\r\n", prefix, CANOPEN_TARGET_NODE_ID, ret);
        UART_Printf("%s node=%u read failed ret=%d\r\n", prefix, CANOPEN_TARGET_NODE_ID, ret);
        return;
    }

    error_code = (uint16_t)(status->latest_error & 0xFFFFU);
    error_register = (uint8_t)((status->latest_error >> 16) & 0xFFU);
    error_bit = (uint8_t)((status->latest_error >> 24) & 0xFFU);
    name = CANopen_FaultNameFromEmergency(error_code, error_bit);

    USB_Printf("%s node=%u SW=0x%04X 603F=0x%04X ER=0x%02X Hist=%u Latest=0x%08lX Code=0x%04X Reg=0x%02X Bit=0x%02X %s\r\n",
               prefix, CANOPEN_TARGET_NODE_ID,
               status->status_word, status->error_code, status->error_register, status->error_history_count,
               (unsigned long)status->latest_error, error_code, error_register, error_bit, name);
    UART_Printf("%s node=%u SW=0x%04X 603F=0x%04X ER=0x%02X Hist=%u Latest=0x%08lX Code=0x%04X Reg=0x%02X Bit=0x%02X %s\r\n",
                prefix, CANOPEN_TARGET_NODE_ID,
                status->status_word, status->error_code, status->error_register, status->error_history_count,
                (unsigned long)status->latest_error, error_code, error_register, error_bit, name);
}

static void USB_HandleVelCommand(char *args) {
    char *end = NULL;
    long value;
    int ret;

    args = skip_spaces(args);
    if (*args == '\0') {
        USB_Printf("ERR VEL needs value\r\n");
        return;
    }

    value = strtol(args, &end, 10);
    if (end == args) {
        USB_Printf("ERR VEL bad value\r\n");
        return;
    }

    ret = SDO_Write_I32(CANOPEN_TARGET_NODE_ID,
                        CANOPEN_TARGET_VELOCITY_INDEX,
                        CANOPEN_TARGET_VELOCITY_SUBIDX,
                        (int32_t)value);
    USB_Printf("%s VEL %ld ret=%d\r\n", ret == 0 ? "OK" : "ERR", value, ret);
    UART_Printf("USB CMD VEL %ld ret=%d\r\n", value, ret);
}

static void USB_HandleReadCommand(void) {
    int32_t value = 0;
    int ret = SDO_Read_I32(CANOPEN_TARGET_NODE_ID,
                           CANOPEN_TARGET_VELOCITY_INDEX,
                           CANOPEN_TARGET_VELOCITY_SUBIDX,
                           &value);

    USB_Printf("%s READ 0x60FF %ld ret=%d\r\n", ret == 0 ? "OK" : "ERR", (long)value, ret);
    UART_Printf("USB CMD READ 0x60FF %ld ret=%d\r\n", (long)value, ret);
}

static void USB_WriteControlword(uint16_t control_word, const char *name) {
    int ret = SDO_Write_U16(CANOPEN_TARGET_NODE_ID, 0x6040U, 0U, control_word);

    USB_Printf("%s %s 0x%04X ret=%d\r\n", ret == 0 ? "OK" : "ERR", name, control_word, ret);
    UART_Printf("USB CMD %s 0x%04X ret=%d\r\n", name, control_word, ret);
}

static void USB_FaultReset(void) {
    int ret_reset;
    int ret_shutdown;

    ret_reset = SDO_Write_U16(CANOPEN_TARGET_NODE_ID, 0x6040U, 0U, 0x0080U);
    osDelay(20);
    ret_shutdown = SDO_Write_U16(CANOPEN_TARGET_NODE_ID, 0x6040U, 0U, 0x0006U);

    USB_Printf("%s FAULTRESET reset_ret=%d shutdown_ret=%d\r\n",
               (ret_reset == 0 && ret_shutdown == 0) ? "OK" : "ERR",
               ret_reset, ret_shutdown);
    UART_Printf("USB CMD FAULTRESET reset_ret=%d shutdown_ret=%d\r\n", ret_reset, ret_shutdown);
}

static void USB_HandleFaultQuery(void) {
    CANopenFaultStatus_t status;
    int ret = CANopen_ReadFaultStatus(&status);
    CANopen_PrintFaultStatus("FAULT", &status, ret);
}

static void USB_HandleControlwordCommand(char *args) {
    uint32_t value = 0U;

    if (!parse_u32_arg(&args, &value)) {
        USB_Printf("ERR CW needs value\r\n");
        return;
    }

    USB_WriteControlword((uint16_t)value, "CW");
}

static void USB_HandleModeCommand(char *args) {
    int32_t value = 0;
    int ret;

    if (!parse_i32_arg(&args, &value)) {
        USB_Printf("ERR MODE needs value\r\n");
        return;
    }

    ret = SDO_Write_U8(CANOPEN_TARGET_NODE_ID, 0x6060U, 0U, (uint8_t)(int8_t)value);
    USB_Printf("%s MODE %ld ret=%d\r\n", ret == 0 ? "OK" : "ERR", (long)value, ret);
    UART_Printf("USB CMD MODE %ld ret=%d\r\n", (long)value, ret);
}

static void USB_HandleSdoReadCommand(char *args) {
    uint32_t index = 0U;
    uint32_t subidx = 0U;
    uint32_t value = 0U;
    int ret;

    if (!parse_u32_arg(&args, &index)) {
        USB_Printf("ERR SDOR needs index\r\n");
        return;
    }
    (void)parse_u32_arg(&args, &subidx);

    ret = SDO_Read_U32(CANOPEN_TARGET_NODE_ID, (uint16_t)index, (uint8_t)subidx, &value);
    USB_Printf("%s SDOR 0x%04lX:%lu raw=0x%08lX u=%lu i=%ld ret=%d\r\n",
               ret == 0 ? "OK" : "ERR",
               (unsigned long)index, (unsigned long)subidx,
               (unsigned long)value, (unsigned long)value, (long)(int32_t)value, ret);
    UART_Printf("USB CMD SDOR 0x%04lX:%lu ret=%d\r\n",
                (unsigned long)index, (unsigned long)subidx, ret);
}

static void USB_HandleSdoWriteCommand(char *args) {
    uint32_t index = 0U;
    uint32_t subidx = 0U;
    int32_t value = 0;
    char type[8];
    int ret = -1;

    if (!parse_u32_arg(&args, &index)) {
        USB_Printf("ERR SDOW needs index\r\n");
        return;
    }
    if (!parse_word_arg(&args, type, sizeof(type))) {
        USB_Printf("ERR SDOW needs type\r\n");
        return;
    }
    if (!parse_i32_arg(&args, &value)) {
        USB_Printf("ERR SDOW needs value\r\n");
        return;
    }
    (void)parse_u32_arg(&args, &subidx);

    if (strcmp(type, "I8") == 0 || strcmp(type, "U8") == 0) {
        ret = SDO_Write_U8(CANOPEN_TARGET_NODE_ID, (uint16_t)index, (uint8_t)subidx, (uint8_t)value);
    } else if (strcmp(type, "I16") == 0 || strcmp(type, "U16") == 0) {
        ret = SDO_Write_U16(CANOPEN_TARGET_NODE_ID, (uint16_t)index, (uint8_t)subidx, (uint16_t)value);
    } else if (strcmp(type, "I32") == 0) {
        ret = SDO_Write_I32(CANOPEN_TARGET_NODE_ID, (uint16_t)index, (uint8_t)subidx, value);
    } else if (strcmp(type, "U32") == 0) {
        ret = SDO_Write_U32(CANOPEN_TARGET_NODE_ID, (uint16_t)index, (uint8_t)subidx, (uint32_t)value);
    } else {
        USB_Printf("ERR SDOW bad type\r\n");
        return;
    }

    USB_Printf("%s SDOW 0x%04lX:%lu %s %ld ret=%d\r\n",
               ret == 0 ? "OK" : "ERR",
               (unsigned long)index, (unsigned long)subidx, type, (long)value, ret);
    UART_Printf("USB CMD SDOW 0x%04lX:%lu %s %ld ret=%d\r\n",
                (unsigned long)index, (unsigned long)subidx, type, (long)value, ret);
}

static void USB_HandleNmtCommand(char *args) {
    CO_NMT_command_t cmd;
    char *state = skip_spaces(args);

    trim_right(state);
    str_to_upper(state);

    if (CO == NULL || CO->NMT == NULL) {
        USB_Printf("ERR NMT not ready\r\n");
        return;
    }

    if (strcmp(state, "OP") == 0 || strcmp(state, "OPERATIONAL") == 0) {
        cmd = CO_NMT_ENTER_OPERATIONAL;
    } else if (strcmp(state, "PRE") == 0 || strcmp(state, "PREOP") == 0 || strcmp(state, "PRE-OP") == 0) {
        cmd = CO_NMT_ENTER_PRE_OPERATIONAL;
    } else if (strcmp(state, "STOP") == 0 || strcmp(state, "STOPPED") == 0) {
        cmd = CO_NMT_ENTER_STOPPED;
    } else if (strcmp(state, "RESETCOMM") == 0 || strcmp(state, "RESET-COMM") == 0) {
        cmd = CO_NMT_RESET_COMMUNICATION;
    } else if (strcmp(state, "RESETNODE") == 0 || strcmp(state, "RESET-NODE") == 0) {
        cmd = CO_NMT_RESET_NODE;
    } else {
        USB_Printf("ERR NMT bad state\r\n");
        return;
    }

    CO_NMT_sendCommand(CO->NMT, cmd, CANOPEN_TARGET_NODE_ID);
    USB_Printf("OK NMT %s node=%u\r\n", state, CANOPEN_TARGET_NODE_ID);
    UART_Printf("USB CMD NMT %s node=%u\r\n", state, CANOPEN_TARGET_NODE_ID);
}

static void USB_HandleCommand(char *line) {
    char *cmd;
    char *args;

    trim_right(line);
    cmd = skip_spaces(line);
    if (*cmd == '\0') {
        return;
    }

    args = cmd;
    while (*args != '\0' && *args != ' ' && *args != '\t') {
        *args = (char)ascii_toupper((uint8_t)*args);
        args++;
    }
    if (*args != '\0') {
        *args++ = '\0';
    }

    if (strcmp(cmd, "VEL") == 0) {
        USB_HandleVelCommand(args);
    } else if (strcmp(cmd, "READ") == 0) {
        USB_HandleReadCommand();
    } else if (strcmp(cmd, "ENABLE") == 0 || strcmp(cmd, "RUN") == 0) {
        USB_WriteControlword(0x000FU, "ENABLE");
    } else if (strcmp(cmd, "STOP") == 0) {
        USB_WriteControlword(0x0006U, "STOP");
    } else if (strcmp(cmd, "FAULTRESET") == 0 || strcmp(cmd, "RESETFAULT") == 0) {
        USB_FaultReset();
    } else if (strcmp(cmd, "FAULT?") == 0 || strcmp(cmd, "FAULT") == 0) {
        USB_HandleFaultQuery();
    } else if (strcmp(cmd, "CW") == 0) {
        USB_HandleControlwordCommand(args);
    } else if (strcmp(cmd, "MODE") == 0) {
        USB_HandleModeCommand(args);
    } else if (strcmp(cmd, "SDOR") == 0) {
        USB_HandleSdoReadCommand(args);
    } else if (strcmp(cmd, "SDOW") == 0) {
        USB_HandleSdoWriteCommand(args);
    } else if (strcmp(cmd, "NMT") == 0) {
        USB_HandleNmtCommand(args);
    } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
        USB_SendHelp();
    } else {
        USB_Printf("ERR unknown command: %s\r\n", cmd);
    }
}

static void CANopen_MonitorFaultStatus(void) {
    CANopenFaultStatus_t status;
    uint8_t has_fault;
    int ret = CANopen_ReadFaultStatus(&status);

    if (ret != 0) {
        return;
    }

    has_fault = ((status.status_word & 0x0008U) != 0U ||
                 status.error_register != 0U ||
                 status.latest_error != 0U) ? 1U : 0U;

    if (has_fault != 0U) {
        if (fault_monitor_had_fault == 0U ||
            fault_monitor_last_status != status.status_word ||
            fault_monitor_last_error_code != status.error_code ||
            fault_monitor_last_error_register != status.error_register ||
            fault_monitor_last_error != status.latest_error) {
            CANopen_PrintFaultStatus("FAULTMON", &status, ret);
        }
    } else if (fault_monitor_had_fault != 0U) {
        USB_Printf("FAULTMON node=%u cleared SW=0x%04X ER=0x%02X\r\n",
                   CANOPEN_TARGET_NODE_ID, status.status_word, status.error_register);
        UART_Printf("FAULTMON node=%u cleared SW=0x%04X ER=0x%02X\r\n",
                    CANOPEN_TARGET_NODE_ID, status.status_word, status.error_register);
    }

    fault_monitor_had_fault = has_fault;
    fault_monitor_last_status = status.status_word;
    fault_monitor_last_error_code = status.error_code;
    fault_monitor_last_error_register = status.error_register;
    fault_monitor_last_error = status.latest_error;
}

static void CANopen_ProcessUsbCdc(void) {
    uint8_t buf[128];
    uint16_t len = USB_CDC_Read(buf, sizeof(buf));
    static char line[USB_CMD_LINE_MAX];
    static uint16_t lineLen = 0U;

    for (uint16_t i = 0U; i < len; i++) {
        uint8_t c = buf[i];

        if (c == '\r' || c == '\n') {
            if (lineLen > 0U) {
                line[lineLen] = '\0';
                UART_Printf("USB CMD RX: %s\r\n", line);
                USB_HandleCommand(line);
                lineLen = 0U;
            }
        } else if (lineLen < (USB_CMD_LINE_MAX - 1U)) {
            line[lineLen++] = (char)c;
        } else {
            lineLen = 0U;
            USB_Printf("ERR command too long\r\n");
        }
    }
}

void CO_CANrxUserHook(uint16_t ident, uint8_t dlc, const uint8_t *data) {
    char line[64];
    int len;

    if (((ident != (0x180U + CANOPEN_TARGET_NODE_ID)) && (ident != (0x280U + CANOPEN_TARGET_NODE_ID))) || (dlc > 8U)) {
        return;
    }

    len = snprintf(line, sizeof(line), "TPDO %03X %u", ident, dlc);
    for (uint8_t i = 0U; (i < dlc) && (len > 0) && (len < (int)(sizeof(line) - 6U)); i++) {
        len += snprintf(&line[len], sizeof(line) - (uint32_t)len, " %02X", data[i]);
    }
    if ((len > 0) && (len < (int)(sizeof(line) - 2U))) {
        line[len++] = '\r';
        line[len++] = '\n';
        (void)USB_CDC_Write((const uint8_t*)line, (uint16_t)len);
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANinterrupt(CO->CANmodule);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANtxInterrupt(CO->CANmodule);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANtxInterrupt(CO->CANmodule);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) {
    if (hcan != &hcan2) return;
    if (CO != NULL && CO->CANmodule != NULL)
        CO_CANtxInterrupt(CO->CANmodule);
}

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

    OD_PERSIST_COMM.x1017_producerHeartbeatTime = CANOPEN_LOCAL_HEARTBEAT_MS;
    OD_PERSIST_COMM.x1016_consumerHeartbeatTime[0] =
        ((uint32_t)CANOPEN_TARGET_NODE_ID << 16) | CANOPEN_TARGET_HEARTBEAT_TIMEOUT_MS;

    uint32_t errInfo;
    err = CO_CANopenInit(CO, NULL, NULL, OD, NULL, 0, 500, 1000, 1000, false, CANOPEN_LOCAL_NODE_ID, &errInfo);
    if (err != CO_ERROR_NO) {
        UART_Printf("CO_CANopenInit failed: %d\r\n", err);
        while (1);
    }

    if (CO->HBcons != NULL) {
        CO_HBconsumer_initCallbackTimeout(CO->HBcons, 0U, NULL, CANopen_HeartbeatTimeoutCallback);
    }

    CO_CANsetNormalMode(CO->CANmodule);
    UART_Printf("CANopenNode initialized, local-ID=%u, target-ID=%u, heartbeat=%ums, target-timeout=%ums\r\n",
                CANOPEN_LOCAL_NODE_ID, CANOPEN_TARGET_NODE_ID,
                CANOPEN_LOCAL_HEARTBEAT_MS, CANOPEN_TARGET_HEARTBEAT_TIMEOUT_MS);
}

void CANopen_Task(void *argument) {
    uint32_t timerNext = 0;
    uint32_t lastFaultMonitorTick = 0U;

    (void)argument;
    CANopen_Init();

    UART_Printf("\r\n=== CANopen Master Ready ===\r\n\r\n");
    osDelay(500);
    USB_Printf("USB CDC command mode ready\r\n");
    USB_SendHelp();

    if (CO->NMT != NULL) {
        CO_NMT_sendCommand(CO->NMT, CO_NMT_ENTER_OPERATIONAL, CANOPEN_TARGET_NODE_ID);
        UART_Printf("NMT: Start node %u\r\n", CANOPEN_TARGET_NODE_ID);
    }

    while (1) {
        uint32_t now = HAL_GetTick();
        static uint32_t lastTick = 0;
        if (lastTick == 0U) {
            lastTick = now;
        }
        uint32_t diff_us = (now - lastTick) * 1000U;
        if (diff_us == 0U) diff_us = 1000U;
        lastTick = now;

        CO_process(CO, false, diff_us, &timerNext);
        CANopen_ProcessUsbCdc();
        if ((now - lastFaultMonitorTick) >= CANOPEN_FAULT_MONITOR_PERIOD_MS) {
            lastFaultMonitorTick = now;
            CANopen_MonitorFaultStatus();
        }

        osDelay(1);
    }
}
