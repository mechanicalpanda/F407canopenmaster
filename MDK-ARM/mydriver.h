#ifndef CO_MYDRIVER_H
#define CO_MYDRIVER_H

#include "CANopen.h"
#include "stm32f4xx_hal.h"
extern CAN_HandleTypeDef hcan;
extern CO_t *CO;

void CAN_Filter_Init(void);
void CO_CANsetConfigurationMode(void *CANptr);
void CO_CANsetNormalMode(void *CANptr);
CO_ReturnError_t CO_CANinit(CO_t *co, uint16_t bitRate);
void CO_timer1ms(void);  // 1ms 定时器中断调用

#endif
