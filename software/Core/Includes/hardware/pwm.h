/*
 * pwm.h
 *
 *  Created on: Nov 10, 2026
 *      Author: Lovis Ramthun
 */

#ifndef INCLUDES_PWM_H_
#define INCLUDES_PWM_H_

#include "stm32f1xx_hal.h"

// Initialisierungsfunktionen
void MX_TIM1_Init(void);
void Motor_PWM_Start(void);

// Steuerungsfunktionen
void Set_HalfBridge1_Duty(uint32_t duty);
void Set_HalfBridge2_Duty(uint32_t duty);

#endif /* INCLUDES_PWM_H_ */
