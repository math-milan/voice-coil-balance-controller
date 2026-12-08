/*
 * motion_irq.h
 *
 * Software-Interrupt fuer den Motion-Takt (docs/arbeitspaket-bandbreite-5x-code.md, C2).
 *
 * Die ADC-ISR meldet "Block fertig" (adc_accumulator, ADC_SAMPLES_PER_MOTION
 * Samples) und pendet diesen Interrupt. Er laeuft mit MOTION_IRQ_PRIORITY:
 * unter ADC/DMA und dem Stromregler (TIM4), ueber I2C und UART. So haengt die
 * Latenz des Motion-Takts nicht mehr von der Vordergrund-Arbeit ab
 * (Telemetrie, EEPROM, Dumps).
 *
 * Als Vektor dient der ungenutzte SPI2-Interrupt (SPI2 ist nicht in Betrieb,
 * die Hardware loest ihn nie aus); ausgeloest wird per NVIC_SetPendingIRQ.
 */
#ifndef MOTION_IRQ_H_
#define MOTION_IRQ_H_

#include <stdint.h>

typedef void (*motion_irq_callback_t)(void *context);

/// @brief Registriert die Motion-Funktion und gibt den Interrupt frei.
///        Vor ADC_Acquisition_Start() aufrufen.
void MOTION_IRQ_INIT(motion_irq_callback_t callback, void *context);

/// @brief Aus der ADC-ISR: Motion-Takt anstossen.
void MOTION_IRQ_TRIGGER(void);

/// @brief Anzahl der Motion-Interrupts seit dem Start (Diagnose).
uint32_t MOTION_IRQ_COUNT(void);

void SPI2_IRQHandler(void);

#endif /* MOTION_IRQ_H_ */
