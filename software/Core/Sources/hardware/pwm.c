#include "hardware/pwm.h"
#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include <stm32f1xx_hal_tim.h>

// Trigger-Positionen in TIM1-Ticks (1 Tick = 13,9 ns); ARR = 3600 = Spitze
#define PWM_ARR               3600u
#define ADC_SAMPLE_TICKS       333u  // 55,5 ADC-Takte = 4,625 µs
#define ADC_LATENCY_TICKS       14u  // Schätzwert, per Edge-Scan kalibrieren
#define SHUNT_LEAD_TICKS      (ADC_SAMPLE_TICKS + ADC_LATENCY_TICKS)
#define CCR4_SHUNT_TRIGGER    (PWM_ARR - SHUNT_LEAD_TICKS)   // PWM2: steigende Flanke beim Hochzählen
#define CCR3_REG_TRIGGER      (PWM_ARR - 125u)               // PWM1: steigende Flanke beim Herunterzählen
#define PWM_CCR_MIN   100u
#define PWM_CCR_MAX  2800u

TIM_HandleTypeDef htim1;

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
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1800;                            // Initialer Duty Cycle: 50% (1800 / 3600)
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;      // Komplementärer Ausgang Polarität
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
    sBreakDeadTimeConfig.DeadTime = 22;                // Totzeit in Takten (72 Takte bei 72 MHz = 1.0 µs Dead-Time) -> 300ns deadtime -> 22
    sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_ENABLE; // Wichtig für TIM1 (MOE Bit automatisch setzen)

    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
    {
        Error_Handler(ERROR_PWM_INIT);
    }

}

/**
 * @brief  Startet TIM1 PWM und die komplementären Ausgänge.
 *         Voraussetzung: MX_TIM1_Init() und ADC_Acquisition_Init() wurden
 *         vorher aufgerufen. Der ADC wird zuerst scharf geschaltet, damit
 *         beim Start des Zählers kein Trigger verloren geht.
 */
void Motor_PWM_Start(void)
{
    ADC_Acquisition_Start();                 // ADC zuerst scharf schalten
    __HAL_TIM_SET_COUNTER(&htim1, 0);

    // Alle Kanäle in einem Schritt freigeben, danach Zähler und MOE starten
    htim1.Instance->CCER |= TIM_CCER_CC1E  | TIM_CCER_CC1NE |
                            TIM_CCER_CC2E  | TIM_CCER_CC2NE |
                            TIM_CCER_CC3E  | TIM_CCER_CC4E;   // CC3/CC4 nur intern
    __HAL_TIM_MOE_ENABLE(&htim1);
    __HAL_TIM_ENABLE(&htim1);
}


// Hilfsfunktionen zum Anpassen der Duty Cycles zur Laufzeit
void Set_HalfBridge1_Duty(uint32_t duty)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);
}

void Set_HalfBridge2_Duty(uint32_t duty)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);
}
