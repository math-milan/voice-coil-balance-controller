/*
 * encoder.c
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 *
 * Hardware-Treiber fuer zwei Inkrementalgeber im Quadratur-Modus (x4).
 * Die Zaehlerregister werden frei laufend betrieben (ARR = 0xFFFF); die
 * Auswertung (Position/Geschwindigkeit) uebernimmt der Sensor-Layer.
 */

#include "hardware/encoder.h"
#include "hardware/gpio_pins.h"
#include "common/error_handler.h"
#include "config/irq_priorities.h"

/*
 * ---------------------------------------------------------------------
 * Eingangsfilter der Geber  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Digitaler Filter der Timer-Eingaenge (0..15). Hoehere Werte unterdruecken
 * Stoerimpulse, begrenzen aber die maximale Eingangsfrequenz. 0 = Filter aus.
 */
#define ENCODER_INPUT_FILTER   0u

/* Freilaufender 16-Bit-Zaehler: natuerlicher Umlauf bei 0xFFFF. */
#define ENCODER_ARR            0xFFFFu

TIM_HandleTypeDef htim2;   /* Geber 1 */
TIM_HandleTypeDef htim3;   /* Geber 2 */

/* Z-Index-Eingang des Menue-Gebers. */
#define ENCODER_INDEX_IRQn       EXTI15_10_IRQn

static Encoder_IndexCallback_t index_callback = NULL;
static void *index_context = NULL;

/**
 * @brief  Initialisiert TIM2 im Encoder-Modus (Quadratur x4) fuer Geber 1.
 *         Der Zaehler ist noch nicht gestartet (siehe Encoder_Start()).
 */
void MX_TIM2_Init(void)
{
    TIM_Encoder_InitTypeDef sConfig = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler         = 0;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = ENCODER_ARR;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;         /* x4: beide Flanken, beide Kanaele */
    sConfig.IC1Polarity  = TIM_ENCODERINPUTPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter    = ENCODER_INPUT_FILTER;
    sConfig.IC2Polarity  = TIM_ENCODERINPUTPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter    = ENCODER_INPUT_FILTER;

    if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
    {
        Error_Handler(ERROR_ENCODER_INIT);
    }
}

/**
 * @brief  Initialisiert TIM3 im Encoder-Modus (Quadratur x4) fuer Geber 2.
 *         Der Zaehler ist noch nicht gestartet (siehe Encoder_Start()).
 */
void MX_TIM3_Init(void)
{
    TIM_Encoder_InitTypeDef sConfig = {0};

    htim3.Instance = TIM3;
    htim3.Init.Prescaler         = 0;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = ENCODER_ARR;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity  = TIM_ENCODERINPUTPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter    = ENCODER_INPUT_FILTER;
    sConfig.IC2Polarity  = TIM_ENCODERINPUTPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter    = ENCODER_INPUT_FILTER;

    if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
    {
        Error_Handler(ERROR_ENCODER_INIT);
    }
}

/**
 * @brief  Startet beide Geber-Schnittstellen. Voraussetzung: MX_TIM2_Init()
 *         und MX_TIM3_Init() wurden vorher aufgerufen.
 */
void Encoder_Start(void)
{
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler(ERROR_ENCODER_INIT);
    }

    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler(ERROR_ENCODER_INIT);
    }
}

/**
 * @brief  Liest den aktuellen Rohzaehlerstand eines Gebers (0..0xFFFF).
 */
int32_t Encoder_GetCount(const TIM_HandleTypeDef *htim)
{
    return (int32_t)__HAL_TIM_GET_COUNTER(htim);
}

/**
 * @brief  Konfiguriert PB12 als Z-Index-Eingang des Menue-Gebers und
 *         registriert den bei jeder steigenden Flanke aufgerufenen Callback.
 */
void Encoder_Index_Init(Encoder_IndexCallback_t callback, void *context)
{
    GPIO_InitTypeDef gpio = {0};

    index_callback = callback;
    index_context  = context;

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Eingang mit Pull-up (Open-Collector-Index) auf steigender Flanke. */
    gpio.Pin  = GPIO_PIN_MENU_INDEX;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIO_PIN_MENU_INDEX_PORT, &gpio);

    HAL_NVIC_SetPriority(ENCODER_INDEX_IRQn, ENCODER_INDEX_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(ENCODER_INDEX_IRQn);
}

/**
 * @brief  EXTI10..15-Interrupt: leitet die Z-Flanke (PB12) an den Callback.
 */
void EXTI15_10_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_MENU_INDEX) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_MENU_INDEX);

        if (index_callback != NULL)
        {
            index_callback(index_context);
        }
    }
}
