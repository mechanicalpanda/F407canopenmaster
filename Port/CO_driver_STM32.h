#ifndef CO_DRIVER_STM32_H
#define CO_DRIVER_STM32_H

#include "CO_driver.h"

#ifdef __cplusplus
extern "C" {
#endif

void CO_CANinterrupt(CO_CANmodule_t* CANmodule);
void CO_CANtxInterrupt(CO_CANmodule_t* CANmodule);

#ifdef __cplusplus
}
#endif

#endif /* CO_DRIVER_STM32_H */
