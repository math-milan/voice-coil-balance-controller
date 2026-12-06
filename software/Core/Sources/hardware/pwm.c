#include "hardware/pwm.h"
#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/gpio_pins.h"
#include <stm32f1xx_hal_tim.h>

// Trigger-Positionen in TIM1-Ticks (1 Tick = 13,9 ns); ARR = 3600 = Spitze
#define ADC_SAMPLE_TICKS       333u  // 55,5 ADC-Takte = 4,625 µs
#define ADC_LATENCY_TICKS       14u  // Schätzwert, per Edge-Scan kalibrieren
#define SHUNT_LEAD_TICKS      (ADC_SAMPLE_TICKS + ADC_LATENCY_TICKS)
#define CCR4_SHUNT_TRIGGER    (PWM_ARR - SHUNT_LEAD_TICKS)   // PWM2: steigende Flanke beim Hochzählen
#define CCR3_REG_TRIGGER      (PWM_ARR - 125u)               // PWM1: steigende Flanke beim Herunterzählen
#define PWM_CCR_MIN   100u
#define PWM_CCR_MAX  2800u
#define PWM_DEADTIME_REG 22u  /* 22 Timer-Ticks * 13,889 ns = 305,6 ns */

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;

static void PWM_Pins_Set_AF(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Pin = GPIO_PIN_PWM_HS1 | GPIO_PIN_PWM_HS2;
    HAL_GPIO_Init(GPIO_PIN_PWM_HS1_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_PWM_LS1 | GPIO_PIN_PWM_LS2;
    HAL_GPIO_Init(GPIO_PIN_PWM_LS1_PORT, &GPIO_InitStruct);
}

static void PWM_Pins_Set_Off(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    HAL_GPIO_WritePin(GPIO_PIN_PWM_HS1_PORT,
                      GPIO_PIN_PWM_HS1 | GPIO_PIN_PWM_HS2,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIO_PIN_PWM_LS1_PORT,
                      GPIO_PIN_PWM_LS1 | GPIO_PIN_PWM_LS2,
                      GPIO_PIN_RESET);

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Pin = GPIO_PIN_PWM_HS1 | GPIO_PIN_PWM_HS2;
    HAL_GPIO_Init(GPIO_PIN_PWM_HS1_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_PWM_LS1 | GPIO_PIN_PWM_LS2;
    HAL_GPIO_Init(GPIO_PIN_PWM_LS1_PORT, &GPIO_InitStruct);
}

static void PWM_CurrentControllerTimer_Init(void)
{
    __HAL_RCC_TIM4_CLK_ENABLE();

    htim4.Instance = TIM4;
    htim4.Init.Prescaler = 71U; /* APB1 timer clock 72 MHz -> 1 MHz */
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = 99U; /* 10 kHz */
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    HAL_NVIC_SetPriority(TIM4_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

/**
 * @brief  Initialisiert TIM1 für 10 kHz PWM (Center-Aligned) mit 2 Halbbrücken,
 *         Totzeit und CC4 als TRGO-Trigger für den externen ADC.
 *         Voraussetzung: Systemtakt (APB2) = 72 MHz.
 */
void MX_TIM1_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    // 1. Timer-Basis-Konfiguration
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;                          // Kein Prescaler -> 72 MHz Timer-Takt
    htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1; // Center-aligned (ideal für Motor-/Brückensteuerung)
    htim1.Init.Period = PWM_ARR;                          // 72 MHz / (2 * 10 kHz) = 3600 für genau 10 kHz PWM-Frequenz
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;                  // Update-Event nach jedem PWM-Zyklus
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

    // 4. CH3 (regulär) und CH4 (injected) als interne Trigger, kein Pin
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse  = CCR3_REG_TRIGGER;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM2;
    sConfigOC.Pulse  = CCR4_SHUNT_TRIGGER;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    // 3. PWM-Kanäle konfigurieren (Kanal 1 und Kanal 2)
    sConfigOC.OCMode = TIM_OCMODE_PWM2;
    sConfigOC.Pulse = 0;                               // PWM2: Low-Side aktiv bei Compare 0
    /* Reverse the compare phase, not the output polarity, so dead-time
       remains non-overlapping at the active-high gate-driver inputs. */
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }


    // 5. Totzeit (Dead-Time) und Break-Features konfigurieren
    sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_ENABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_ENABLE;
    sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_1;
    sBreakDeadTimeConfig.DeadTime = PWM_DEADTIME_REG;
    sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;

    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    PWM_CurrentControllerTimer_Init();
}

/**
 * @brief  Startet TIM1 PWM und die komplementären Ausgänge.
 *         Voraussetzung: MX_TIM1_Init() und ADC_Acquisition_Init() wurden
 *         vorher aufgerufen. Der ADC wird zuerst scharf geschaltet, damit
 *         beim Start des Zählers kein Trigger verloren geht.
 */
void Motor_PWM_Start(void)
{
    PWM_Pins_Set_AF();
    __HAL_TIM_SET_COUNTER(&htim1, 0);

    /* Freigeben der Compare-Kanaele, damit TIM1 CC3/CC4 fuer den ADC
       als externe Trigger erzeugt werden koennen. */
    if (HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }
    if (HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

    // Alle Kanäle in einem Schritt freigeben, danach Zähler und MOE starten
    htim1.Instance->CCER |= TIM_CCER_CC1E  | TIM_CCER_CC1NE |
                            TIM_CCER_CC2E  | TIM_CCER_CC2NE |
                            TIM_CCER_CC3E  | TIM_CCER_CC4E;   // CC3/CC4 nur intern
    __HAL_TIM_MOE_ENABLE(&htim1);
    __HAL_TIM_ENABLE(&htim1);

    /* Start shortly after the injected ADC conversion at the TIM1 peak. */
    __HAL_TIM_SET_COUNTER(&htim4, 45U);
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }
}

void Motor_PWM_Stop(void)
{
    if (htim1.Instance != TIM1)
    {
        return;
    }

    __HAL_TIM_MOE_DISABLE(&htim1);
    HAL_TIM_Base_Stop_IT(&htim4);
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    htim1.Instance->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                              TIM_CCER_CC2E | TIM_CCER_CC2NE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_DISABLE(&htim1);

    /* Active-high gate-driver inputs: keep both sides disabled. */
    PWM_Pins_Set_Off();
}

// Hilfsfunktionen zum Anpassen der Duty Cycles zur Laufzeit
void Set_HalfBridge1_Duty(uint32_t duty)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
                          (duty > PWM_CCR_MAX) ? PWM_CCR_MAX : duty);
}

void Set_HalfBridge2_Duty(uint32_t duty)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2,
                          (duty > PWM_CCR_MAX) ? PWM_CCR_MAX : duty);
}
