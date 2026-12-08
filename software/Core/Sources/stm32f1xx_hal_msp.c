/**
 ******************************************************************************
 * @file    stm32f1xx_hal_msp.c
 * @brief   MSP-Initialisierung (MCU Support Package).
 *
 * Hier liegt die Low-Level-Initialisierung, die von der HAL aufgerufen wird:
 *   HAL_MspInit()             <- HAL_Init()
 *   HAL_TIM_PWM_MspInit()     <- HAL_TIM_PWM_Init()     (Takt fuer TIM1)
 *   HAL_TIM_Encoder_MspInit() <- HAL_TIM_Encoder_Init() (Remap + Pins TIM2/TIM3)
 *   HAL_I2C_MspInit()         <- HAL_I2C_Init()         (Pins fuer I2C1)
 *   HAL_CAN_MspInit()         <- HAL_CAN_Init()         (Pins + NVIC fuer CAN1)
 *
 * Ohne diese Datei bleibt TIM1 ohne Takt. Das PWM-Hardwaremodul konfiguriert
 * PA8/PA9/PB13/PB14 selbst als Alternate-Function-Ausgaenge.
 ******************************************************************************
 */

#include "stm32f1xx_hal.h"
#include "hardware/gpio_pins.h"
#include "config/irq_priorities.h"

/**
 * @brief  Globale MSP-Initialisierung: Takte fuer AFIO/PWR und Debug-Pins.
 */
void HAL_MspInit(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Nur SWD (SWDIO/SWCLK) aktiv lassen, JTAG-Pins PA15/PB3/PB4 als GPIO frei. */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* UCC27734 inputs are active-high, so keep both switches disabled. */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Pull    = GPIO_NOPULL;

    HAL_GPIO_WritePin(GPIO_PIN_PWM_HS1_PORT,
                      GPIO_PIN_PWM_HS1 | GPIO_PIN_PWM_HS2,
                      GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = GPIO_PIN_PWM_HS1 | GPIO_PIN_PWM_HS2;
    HAL_GPIO_Init(GPIO_PIN_PWM_HS1_PORT, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIO_PIN_PWM_LS1_PORT,
                      GPIO_PIN_PWM_LS1 | GPIO_PIN_PWM_LS2,
                      GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = GPIO_PIN_PWM_LS1 | GPIO_PIN_PWM_LS2;
    HAL_GPIO_Init(GPIO_PIN_PWM_LS1_PORT, &GPIO_InitStruct);
}

/**
 * @brief  MSP-Initialisierung fuer TIM1.
 *         Die PWM-Pins werden vom PWM-Hardwaremodul konfiguriert.
 */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        __HAL_RCC_TIM1_CLK_ENABLE();
    }
}

/**
 * @brief  MSP-Deinitialisierung fuer die PWM-Kanaele.
 */
void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        __HAL_RCC_TIM1_CLK_DISABLE();
    }
}

/**
 * @brief  MSP-Initialisierung fuer die beiden Inkrementalgeber.
 *         Beide Timer werden per Partial-Remap auf kollisionsfreie Pins gelegt:
 *           TIM2 (Geber 1): CH1 -> PA15, CH2 -> PB3   (Partial-Remap 1)
 *           TIM3 (Geber 2): CH1 -> PB4,  CH2 -> PB5   (Partial-Remap)
 *         PA15/PB3/PB4 sind nur nutzbar, weil HAL_MspInit() per
 *         __HAL_AFIO_REMAP_SWJ_NOJTAG() das JTAG freigibt (SWD bleibt aktiv).
 *         Die Eingaenge werden als schwebende Eingaenge konfiguriert; bei
 *         Open-Collector-Gebern GPIO_PULLUP statt GPIO_NOPULL verwenden.
 */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        GPIO_InitTypeDef GPIO_InitStruct = {0};

        __HAL_RCC_TIM2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        __HAL_AFIO_REMAP_TIM2_PARTIAL_1();

        /* TIM2_CH1 / ETR -> PA15 */
        GPIO_InitStruct.Pin  = GPIO_PIN_ENCODER1_CH1;
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIO_PIN_ENCODER1_CH1_PORT, &GPIO_InitStruct);

        /* TIM2_CH2 -> PB3 */
        GPIO_InitStruct.Pin  = GPIO_PIN_ENCODER1_CH2;
        HAL_GPIO_Init(GPIO_PIN_ENCODER1_CH2_PORT, &GPIO_InitStruct);
    }
    else if (htim->Instance == TIM3)
    {
        GPIO_InitTypeDef GPIO_InitStruct = {0};

        __HAL_RCC_TIM3_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        __HAL_AFIO_REMAP_TIM3_PARTIAL();

        /* TIM3_CH1 -> PB4, TIM3_CH2 -> PB5 */
        GPIO_InitStruct.Pin  = GPIO_PIN_ENCODER2_CH1 | GPIO_PIN_ENCODER2_CH2;
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIO_PIN_ENCODER2_CH1_PORT, &GPIO_InitStruct);
    }
}

/**
 * @brief  MSP-Deinitialisierung fuer die beiden Inkrementalgeber.
 */
void HAL_TIM_Encoder_MspDeInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        __HAL_RCC_TIM2_CLK_DISABLE();

        HAL_GPIO_DeInit(GPIO_PIN_ENCODER1_CH1_PORT, GPIO_PIN_ENCODER1_CH1);
        HAL_GPIO_DeInit(GPIO_PIN_ENCODER1_CH2_PORT, GPIO_PIN_ENCODER1_CH2);
    }
    else if (htim->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_DISABLE();

        HAL_GPIO_DeInit(GPIO_PIN_ENCODER2_CH1_PORT, GPIO_PIN_ENCODER2_CH1 | GPIO_PIN_ENCODER2_CH2);
    }
}

/**
 * @brief  MSP-Initialisierung fuer I2C1 (TMP102).
 *         PB8 -> I2C1_SCL, PB9 -> I2C1_SDA (AFIO-Remap), Open-Drain
 *         mit externen Pull-ups.
 *         Der TMP102 wird asynchron (HAL_I2C_Mem_Read_IT/Mem_Write_IT)
 *         betrieben, daher sind die I2C1-Interrupts freigeschaltet.
 */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        GPIO_InitTypeDef GPIO_InitStruct = {0};

        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_AFIO_REMAP_I2C1_ENABLE();

        GPIO_InitStruct.Pin   = GPIO_PIN_I2C1_SCL | GPIO_PIN_I2C1_SDA;
        GPIO_InitStruct.Mode  = GPIO_MODE_AF_OD;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIO_PIN_I2C1_SCL_PORT, &GPIO_InitStruct);

        __HAL_RCC_I2C1_CLK_ENABLE();

        /* Unter dem Motion-Interrupt (MOTION_IRQ_PRIORITY = 3). */
        HAL_NVIC_SetPriority(I2C1_EV_IRQn, PERIPHERAL_IRQ_PRIORITY, 0U);
        HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
        HAL_NVIC_SetPriority(I2C1_ER_IRQn, PERIPHERAL_IRQ_PRIORITY, 0U);
        HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    }
}

/**
 * @brief  MSP-Deinitialisierung fuer I2C1.
 */
void HAL_I2C_MspDeInit(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        __HAL_RCC_I2C1_CLK_DISABLE();

        HAL_GPIO_DeInit(GPIO_PIN_I2C1_SCL_PORT, GPIO_PIN_I2C1_SCL | GPIO_PIN_I2C1_SDA);
        HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
        HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    }
}

/**
 * @brief  MSP-Initialisierung fuer USART3-Telemetrie auf PB10/PB11.
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        GPIO_InitTypeDef GPIO_InitStruct = {0};

        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_USART3_CLK_ENABLE();

        GPIO_InitStruct.Pin = GPIO_PIN_USART3_TX;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIO_PIN_USART3_TX_PORT, &GPIO_InitStruct);

        GPIO_InitStruct.Pin = GPIO_PIN_USART3_RX;
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIO_PIN_USART3_RX_PORT, &GPIO_InitStruct);
    }
}

/**
 * @brief  MSP-Deinitialisierung fuer USART3.
 */
void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        __HAL_RCC_USART3_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIO_PIN_USART3_TX_PORT, GPIO_PIN_USART3_TX);
        HAL_GPIO_DeInit(GPIO_PIN_USART3_RX_PORT, GPIO_PIN_USART3_RX);
    }
}

/**
 * @brief  MSP-Initialisierung fuer CAN1 (bxCAN).
 *         PA11 -> CAN_RX (Eingang, kein AFIO-Remap)
 *         PA12 -> CAN_TX (Alternate Function Push-Pull)
 *         Zusaetzlich werden die vier CAN-Interruptvektoren in der NVIC
 *         freigeschaltet. Die Prioritaet liegt unter der des 10-kHz-
 *         Stromreglers (ADC1_2, Prio 1).
 */
void HAL_CAN_MspInit(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        GPIO_InitTypeDef GPIO_InitStruct = {0};

        __HAL_RCC_CAN1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        /* CAN_RX: PA11 als Eingang (der Transceiver treibt den Pegel). */
        GPIO_InitStruct.Pin  = GPIO_PIN_CAN_RX;
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIO_PIN_CAN_RX_PORT, &GPIO_InitStruct);

        /* CAN_TX: PA12 als Alternate Function Push-Pull. */
        GPIO_InitStruct.Pin   = GPIO_PIN_CAN_TX;
        GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIO_PIN_CAN_TX_PORT, &GPIO_InitStruct);

        HAL_NVIC_SetPriority(USB_HP_CAN1_TX_IRQn, CAN_IRQ_PRIORITY, 0);
        HAL_NVIC_EnableIRQ(USB_HP_CAN1_TX_IRQn);

        HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, CAN_IRQ_PRIORITY, 0);
        HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

        HAL_NVIC_SetPriority(CAN1_RX1_IRQn, CAN_IRQ_PRIORITY, 0);
        HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);

        HAL_NVIC_SetPriority(CAN1_SCE_IRQn, CAN_IRQ_PRIORITY, 0);
        HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    }
}

/**
 * @brief  MSP-Deinitialisierung fuer CAN1.
 */
void HAL_CAN_MspDeInit(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        __HAL_RCC_CAN1_CLK_DISABLE();

        HAL_GPIO_DeInit(GPIO_PIN_CAN_RX_PORT, GPIO_PIN_CAN_RX | GPIO_PIN_CAN_TX);

        HAL_NVIC_DisableIRQ(USB_HP_CAN1_TX_IRQn);
        HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
        HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
        HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);
    }
}
