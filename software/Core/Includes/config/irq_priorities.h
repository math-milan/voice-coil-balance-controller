/*
 * irq_priorities.h
 *
 * Alle NVIC-Prioritaeten der Firmware an einer Stelle.
 *
 * Gruppe 4 (HAL_Init): nur Preemption-Prioritaet, 0 = hoechste. Die
 * Subprioritaet wird in Gruppe 4 ignoriert und ist hier nur der
 * Vollstaendigkeit halber mitgefuehrt.
 *
 *   0  Ueberspannungs-Eingang (EXTI)
 *   1  ADC/DMA (Akkumulator, Blockumschaltung, Strommessung)
 *   2  TIM4 (Stromregler 10 kHz), CAN, Encoder-Index
 *   3  Motion-ISR (Software-Interrupt nach "Block fertig", motion_irq.c)
 *   4  I2C (TMP102/EEPROM), USART3
 *  15  SysTick
 *
 * Reihenfolge muss erhalten bleiben: Stromregler ueber Motion-ISR, Motion-ISR
 * ueber I2C/UART (siehe Pruefungen unten).
 */
#ifndef IRQ_PRIORITIES_H_
#define IRQ_PRIORITIES_H_

/* Schutz */
#define OVERVOLTAGE_IRQ_PRIORITY         0U

/* Messkette */
#define ADC_DMA_IRQ_PRIORITY             1U
#define ADC_DMA_IRQ_SUBPRIORITY          0U
#define ADC_IRQ_PRIORITY                 1U
#define ADC_IRQ_SUBPRIORITY              1U

/* Stromregler und schnelle Peripherie */
#define CURRENT_CTRL_TIM_IRQ_PRIORITY    2U
#define ENCODER_INDEX_IRQ_PRIORITY       2U
#define CAN_IRQ_PRIORITY                 2U

/* Motion-Takt (Software-Interrupt) */
#define MOTION_IRQ_PRIORITY              3U

/* Langsame Peripherie: I2C, UART */
#define PERIPHERAL_IRQ_PRIORITY          4U
#define COMM_UART_IRQ_PRIORITY           PERIPHERAL_IRQ_PRIORITY

#if CURRENT_CTRL_TIM_IRQ_PRIORITY >= MOTION_IRQ_PRIORITY
#error "Stromregler (TIM4) muss den Motion-Interrupt unterbrechen koennen"
#endif
#if MOTION_IRQ_PRIORITY >= PERIPHERAL_IRQ_PRIORITY
#error "Motion-Interrupt muss I2C/UART unterbrechen koennen"
#endif
#if ADC_DMA_IRQ_PRIORITY > CURRENT_CTRL_TIM_IRQ_PRIORITY
#error "ADC/DMA darf nicht unter dem Stromregler liegen"
#endif

#endif /* IRQ_PRIORITIES_H_ */
