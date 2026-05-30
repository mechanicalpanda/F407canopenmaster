#ifndef CO_DRIVER_STM32_H
#define CO_DRIVER_STM32_H

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化 CANopenNode，在 FreeRTOS 任务中调用 */
int CANopenNode_Init(void);

/* CAN 接收中断处理 */
void CANopenNode_RxISR(uint32_t id, uint8_t *data, uint8_t dlc);

#ifdef __cplusplus
}
#endif
#endif /* CO_DRIVER_STM32_H */
