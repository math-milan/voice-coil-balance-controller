/*
 * adc.h
 *
 *  Created on: Nov 10, 2026
 *      Author: Lovis Ramthun
 */

#ifndef INCLUDES_ADC_ACQUISITION_C_H_
#define INCLUDES_ADC_ACQUISITION_C_H_

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include "common/adc_accumulator.h"
#include "controllers/motion_timing_config.h"

/* ------------------------------------------------------------------ */
/* Indices into adc_regular[]                                          */
/* ------------------------------------------------------------------ */
#define ADC_REG_BUS_VOLTAGE   0u   /* PA0 / ADC1_IN0 */
#define ADC_REG_PT1000        1u   /* PA1 / ADC1_IN1 */
#define ADC_REG_ANALOG_A      2u   /* PA2 / ADC1_IN2 */
#define ADC_REG_ANALOG_B      3u   /* PA3 / ADC1_IN3 */
#define ADC_REG_COUNT         4u



/* ------------------------------------------------------------------ */
/* Handles                                                             */
/* ------------------------------------------------------------------ */
/* Defined in pwm.c. Must be configured by MX_TIM1_Init() before
 * ADC_Acquisition_Init() is called. */
extern TIM_HandleTypeDef htim1;

/* Defined in adc_acquisition.c. */
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

/* ------------------------------------------------------------------ */
/* Acquisition results                                                 */
/* ------------------------------------------------------------------ */
/* Raw 12-bit, right-aligned. Updated by circular DMA. */
extern volatile uint16_t adc_regular[ADC_REG_COUNT];

/* Last raw value of the injected PA7 conversion (shunt), set in the ISR. */
extern volatile uint16_t adc_injected;

/* Number of injected conversions since reset (sanity check of the trigger rate). */
extern volatile uint32_t adc_injected_count;

/* Advances once per completed 10-kHz regular ADC scan. */
extern volatile uint32_t adc_regular_sequence;
extern volatile uint32_t adc_regular_timestamp;

/* ISR accumulator: every regular scan is summed here (see adc_accumulator.h). */
extern adc_accumulator_t adc_regular_acc;

/* ADC regular trigger period in DWT cycles (72 MHz / 10 kHz). */
#define ADC_REGULAR_CYCLES_PER_SAMPLE  (MOTION_CPU_CLOCK_HZ / ADC_REGULAR_FS_HZ)

/* Set to 1 by the ISR callbacks; clear them in the consumer. */
extern volatile uint8_t adc_regular_ready;

typedef void (*ADC_CurrentCallback_t)(uint16_t current,
                                      void *context);



/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */



void ADC_Acquisition_Init(void);

void ADC_RegisterCurrentCallback(ADC_CurrentCallback_t callback, void *context);

/* Arm the ADC. Call once after ADC_Acquisition_Init(), before the TIM1 PWM
 * outputs are enabled. Starts the regular DMA sequence (triggered by
 * TIM1_CC3 / 10 kHz) and arms the injected group (triggered by TIM1_CC4). */
void ADC_Acquisition_Start(void);

/* Starts the TIM1 CH4 compare event (CCR4 = ARR) that triggers the
 * injected shunt conversion. Call when starting the PWM. */
void ADC_Acquisition_StartTIM1ShuntTrigger(void);

/* ------------------------------------------------------------------ */
/* Interrupt handlers (declared for visibility; called by the NVIC)    */
/* ------------------------------------------------------------------ */
void DMA1_Channel1_IRQHandler(void);
void ADC1_2_IRQHandler(void);


#endif /* INCLUDES_ADC_ACQUISITION_C_H_ */
