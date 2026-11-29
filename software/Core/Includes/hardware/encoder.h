/*
 * encoder.h
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 */

#ifndef INCLUDES_ENCODER_H_
#define INCLUDES_ENCODER_H_

#include "stm32f1xx_hal.h"

/* Timer-Handles der beiden Geber (definiert in encoder.c). */
extern TIM_HandleTypeDef htim2;   /* Geber 1 */
extern TIM_HandleTypeDef htim3;   /* Geber 2 */

/* Inkrementalgeber-Hardware: zwei Geber im Quadratur-Modus (x4) auf TIM2/TIM3.
 *
 * Pins (Partial-Remap, da die Default-Pins mit dem ADC kollidieren):
 *   Geber 1 / TIM2: CH1 -> PA15, CH2 -> PB3
 *   Geber 2 / TIM3: CH1 -> PB4,  CH2 -> PB5, Z (Index) -> PB12
 * PA15/PB3/PB4 werden durch __HAL_AFIO_REMAP_SWJ_NOJTAG() (siehe HAL_MspInit)
 * fuer die Alternate Function freigegeben.
 *
 * Der Zaehler laeuft frei ueber 0..0xFFFF und wird vom Sensor-Layer
 * (sensors/motor_sensors.h, sensors/menu_encoder.h) als 16-Bit-Differenz
 * ausgewertet.
 */

// Initialisierungsfunktionen (Encoder-Modus, noch nicht gestartet)
void MX_TIM2_Init(void);   /* Geber 1 */
void MX_TIM3_Init(void);   /* Geber 2 */

// Startet beide Geber-Schnittstellen
void Encoder_Start(void);

// Rohzaehlerstand (16 Bit, 0..0xFFFF) eines Gebers lesen
int32_t Encoder_GetCount(const TIM_HandleTypeDef *htim);

/* Z-Eingang (Index/Nullimpuls) des Menue-Gebers auf PB12. Wird als Eingang
 * mit Pull-up und Interrupt auf steigender Flanke konfiguriert; bei jeder
 * Flanke ruft die ISR den registrierten Callback auf. */
typedef void (*Encoder_IndexCallback_t)(void *context);

// Konfiguriert PB12 als Z-Index-Eingang und registriert den Callback
void Encoder_Index_Init(Encoder_IndexCallback_t callback, void *context);

#endif /* INCLUDES_ENCODER_H_ */
