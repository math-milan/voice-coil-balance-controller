
#ifndef HARDWARE_GPIO_IRQ_H_
#define HARDWARE_GPIO_IRQ_H_

#include <stdint.h>
#include <stdbool.h>
#include "stm32f1xx_hal.h"

/// Richtet Pin als EXTI-Eingang (beide Flanken) ein. Bei jeder Flanke schreibt
/// die ISR den Pegel (true = High) nach *state_out. Der Anfangszustand wird
/// sofort geschrieben.
/// @return false bei ungueltigen Parametern oder wenn die EXTI-Line schon belegt ist
bool GpioIrq_Init(GPIO_TypeDef *port, uint16_t pin, uint32_t pull,
                  uint32_t nvic_prio, volatile bool *state_out);

#endif /* HARDWARE_GPIO_IRQ_H_ */