#ifndef HARDWARE_GPIO_PINS_H_
#define HARDWARE_GPIO_PINS_H_

#include "stm32f1xx_hal.h"

/* ADC inputs */
#define GPIO_PIN_ADC_BUS_VOLTAGE_PORT   GPIOA
#define GPIO_PIN_ADC_BUS_VOLTAGE        GPIO_PIN_0
#define GPIO_PIN_ADC_PT1000_PORT        GPIOA
#define GPIO_PIN_ADC_PT1000             GPIO_PIN_1
#define GPIO_PIN_ADC_ANALOG_A_PORT      GPIOA
#define GPIO_PIN_ADC_ANALOG_A           GPIO_PIN_2
#define GPIO_PIN_ADC_ANALOG_B_PORT      GPIOA
#define GPIO_PIN_ADC_ANALOG_B           GPIO_PIN_3
#define GPIO_PIN_ADC_SHUNT_PORT         GPIOA
#define GPIO_PIN_ADC_SHUNT              GPIO_PIN_7

/* Board H/L wiring is crossed relative to TIM1: HS uses CHxN, LS uses CHx. */
#define GPIO_PIN_PWM_HS1_PORT           GPIOB
#define GPIO_PIN_PWM_HS1                GPIO_PIN_13
#define GPIO_PIN_PWM_HS2_PORT           GPIOB
#define GPIO_PIN_PWM_HS2                GPIO_PIN_14
#define GPIO_PIN_PWM_LS1_PORT           GPIOA
#define GPIO_PIN_PWM_LS1                GPIO_PIN_8
#define GPIO_PIN_PWM_LS2_PORT           GPIOA
#define GPIO_PIN_PWM_LS2                GPIO_PIN_9

/* Incremental encoders */
#define GPIO_PIN_ENCODER1_CH1_PORT      GPIOA
#define GPIO_PIN_ENCODER1_CH1           GPIO_PIN_15
#define GPIO_PIN_ENCODER1_CH2_PORT      GPIOB
#define GPIO_PIN_ENCODER1_CH2           GPIO_PIN_3
#define GPIO_PIN_ENCODER2_CH1_PORT      GPIOB
#define GPIO_PIN_ENCODER2_CH1           GPIO_PIN_4
#define GPIO_PIN_ENCODER2_CH2_PORT      GPIOB
#define GPIO_PIN_ENCODER2_CH2           GPIO_PIN_5

/* Menu encoder index and encoder-menu button */
#define GPIO_PIN_MENU_INDEX_PORT        GPIOB
#define GPIO_PIN_MENU_INDEX             GPIO_PIN_12
#define GPIO_PIN_MENU_BUTTON_PORT       GPIOB
#define GPIO_PIN_MENU_BUTTON            GPIO_PIN_1

/* Over-voltage interrupt */
#define GPIO_PIN_OVERVOLTAGE_PORT       GPIOB
#define GPIO_PIN_OVERVOLTAGE            GPIO_PIN_12

/* I2C1 and OLED/TMP102 */
#define GPIO_PIN_I2C1_SCL_PORT          GPIOB
#define GPIO_PIN_I2C1_SCL               GPIO_PIN_8
#define GPIO_PIN_I2C1_SDA_PORT          GPIOB
#define GPIO_PIN_I2C1_SDA               GPIO_PIN_9

/* CAN1 */
#define GPIO_PIN_CAN_RX_PORT            GPIOA
#define GPIO_PIN_CAN_RX                 GPIO_PIN_11
#define GPIO_PIN_CAN_TX_PORT            GPIOA
#define GPIO_PIN_CAN_TX                 GPIO_PIN_12

/* USART3 serial telemetry */
#define GPIO_PIN_USART3_TX_PORT         GPIOB
#define GPIO_PIN_USART3_TX              GPIO_PIN_10
#define GPIO_PIN_USART3_RX_PORT         GPIOB
#define GPIO_PIN_USART3_RX              GPIO_PIN_11

/* Status LED (active low) */
#define GPIO_PIN_STATUS_LED_PORT        GPIOA
#define GPIO_PIN_STATUS_LED             GPIO_PIN_10

#endif /* HARDWARE_GPIO_PINS_H_ */
