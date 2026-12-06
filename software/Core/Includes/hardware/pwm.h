/*
 * pwm.h
 *
 *  Created on: Nov 10, 2026
 *      Author: Lovis Ramthun
 */

#ifndef INCLUDES_PWM_H_
#define INCLUDES_PWM_H_

#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim4;

/* TIM1-Periode (Center-Aligned, 10 kHz): Duty-Werte beziehen sich auf PWM_ARR. */
#define PWM_ARR               3600u

// Initialisierungsfunktionen
void MX_TIM1_Init(void);
void Motor_PWM_Start(void);
void Motor_PWM_Stop(void);

// Steuerungsfunktionen
/* RUNTIME-CONFIGURATION: Duty-Cycle der Halbbruecke 1 setzen. */
void Set_HalfBridge1_Duty(uint32_t duty);

/* RUNTIME-CONFIGURATION: Duty-Cycle der Halbbruecke 2 setzen. */
void Set_HalfBridge2_Duty(uint32_t duty);

#endif /* INCLUDES_PWM_H_ */
