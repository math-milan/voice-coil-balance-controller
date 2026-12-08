/*
 * adc.c
 *
 *  Created on: Nov 10, 2026
 *      Author: gustj
 */


/*
 * adc_acquisition.c
 *
 * Target: STM32F103C8T6, STM32Cube HAL
 *
 * ADC1 regular group:
 *   PA0 / ADC1_IN0 = Bus voltage
 *   PA1 / ADC1_IN1 = PT1000
 *   PA2 / ADC1_IN2 = Analog A
 *   PA3 / ADC1_IN3 = Analog B
 * Trigger: TIM1_CC3 compare event at 10 kHz
 * DMA: DMA1_Channel1, circular, 4 half-word values
 *
 * ADC1 injected group:
 *   PA7 / ADC1_IN7 = Shunt sense
 * Trigger: TIM1_CC4
 * Intended for one sample at the TIM1 center-aligned counter peak:
 *   TIM1_CCR4 = TIM1_ARR
 *
 * IMPORTANT:
 * - This file assumes TIM1 is already configured in center-aligned PWM mode.
 * - TIM1 channel 4 must be unused by PWM/output functions.
 * - Configure TIM1's PWM channels in MX_TIM1_Init(), then call
 *   ADC_Acquisition_Init() before starting the PWM outputs
 *   (Motor_PWM_Start() arms the ADC first on purpose).
 * - The regular group is triggered by TIM1_CC3, the injected group by
 *   TIM1_CC4 (both are internal ADC triggers, no external pin).
 * - Set ADC clock to PCLK2/6 (12 MHz with a 72 MHz PCLK2).
 */



#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "hardware/adc_acquisition.h"
#include "hardware/gpio_pins.h"
#include "common/error_handler.h"
#include "common/adc_accumulator.h"
#include "config/timing_config.h"
#include "config/irq_priorities.h"
#include "hardware/motion_irq.h"

/* TIM1 is defined in pwm.c. */
extern TIM_HandleTypeDef htim1;

/* ADC handle owned by this module; referenced elsewhere via the extern
 * declaration in adc_acquisition.h. */
ADC_HandleTypeDef hadc1;

DMA_HandleTypeDef hdma_adc1;

static ADC_CurrentCallback_t current_callback = NULL;
static void *current_context = NULL;

/* Regular conversion results, updated by circular DMA.
 * Index 0..3 corresponds to PA0..PA3.
 */
volatile uint16_t adc_regular[4] = {0};
volatile uint8_t adc_regular_ready = 0;

/* Lueckenlose Erfassung: jede regulaere Wandlung wird in der ISR aufaddiert.
 * Nach ADC_SAMPLES_PER_MOTION Samples schaltet die ISR den Puffer um und
 * stoesst den Motion-Takt an (motion_irq.c); der Sensor-Controller holt dort
 * den fertigen Block ab (C1/C2). */
adc_accumulator_t adc_regular_acc;

/* Last raw value of the injected PA7 conversion (shunt). Set in the ISR so the
 * injected channel can be observed independent of the registered callback. */
volatile uint16_t adc_injected = 0;

/* Counts injected conversions; a value of ~10000 after 1 s confirms the
 * TIM1_CC4 trigger runs at 10 kHz. */
volatile uint32_t adc_injected_count = 0;
volatile uint32_t adc_regular_sequence = 0;
volatile uint32_t adc_regular_timestamp = 0;

static void ADC_GPIO_Init(void);
static void ADC_DMA_Init(void);
static void ADC1_Init_Custom(void);
static void ADC_Check(HAL_StatusTypeDef status, error_code_t error);

/* Route any failed HAL call into the project-wide error handling. */
static void ADC_Check(HAL_StatusTypeDef status, error_code_t error)
{
    if (status != HAL_OK)
        Error_Handler(error);
}

static void ADC_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio.Pin  = GPIO_PIN_ADC_BUS_VOLTAGE | GPIO_PIN_ADC_PT1000 |
                GPIO_PIN_ADC_ANALOG_A | GPIO_PIN_ADC_ANALOG_B |
                GPIO_PIN_ADC_SHUNT;
    gpio.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIO_PIN_ADC_BUS_VOLTAGE_PORT, &gpio);
}

static void ADC_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_adc1.Instance                 = DMA1_Channel1;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;

    ADC_Check(HAL_DMA_Init(&hdma_adc1), ERROR_ADC_INIT);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, ADC_DMA_IRQ_PRIORITY, ADC_DMA_IRQ_SUBPRIORITY);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

static void ADC1_Init_Custom(void)
{
    ADC_ChannelConfTypeDef channel = {0};
    ADC_InjectionConfTypeDef injected = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode          = ADC_SCAN_ENABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T1_CC3;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 4;

    ADC_Check(HAL_ADC_Init(&hadc1), ERROR_ADC_INIT);

    /* Regular sequence: PA0, PA1, PA2, PA3 */
    channel.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;

    channel.Channel = ADC_CHANNEL_0;
    channel.Rank = ADC_REGULAR_RANK_1;
    ADC_Check(HAL_ADC_ConfigChannel(&hadc1, &channel), ERROR_ADC_INIT);

    channel.Channel = ADC_CHANNEL_1;
    channel.Rank = ADC_REGULAR_RANK_2;
    ADC_Check(HAL_ADC_ConfigChannel(&hadc1, &channel), ERROR_ADC_INIT);

    channel.Channel = ADC_CHANNEL_2;
    channel.Rank = ADC_REGULAR_RANK_3;
    ADC_Check(HAL_ADC_ConfigChannel(&hadc1, &channel), ERROR_ADC_INIT);

    channel.Channel = ADC_CHANNEL_3;
    channel.Rank = ADC_REGULAR_RANK_4;
    ADC_Check(HAL_ADC_ConfigChannel(&hadc1, &channel), ERROR_ADC_INIT);

    /* Injected sequence: PA7 / ADC1_IN7 */
    injected.InjectedChannel               = ADC_CHANNEL_7;
    injected.InjectedRank                  = ADC_INJECTED_RANK_1;
    injected.InjectedNbrOfConversion       = 1;
    injected.InjectedSamplingTime          = ADC_SAMPLETIME_55CYCLES_5;
    injected.ExternalTrigInjecConv         = ADC_EXTERNALTRIGINJECCONV_T1_CC4;
    injected.AutoInjectedConv              = DISABLE;
    injected.InjectedDiscontinuousConvMode = DISABLE;
    injected.InjectedOffset                = 0;

    ADC_Check(HAL_ADCEx_InjectedConfigChannel(&hadc1, &injected), ERROR_ADC_INIT);

    /* Enable ADC1_2 interrupt for injected conversion complete. */
    HAL_NVIC_SetPriority(ADC1_2_IRQn, ADC_IRQ_PRIORITY, ADC_IRQ_SUBPRIORITY);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

/*
 * Call after MX_GPIO_Init() / clock setup and after MX_TIM1_Init(),
 * but before starting TIM1 PWM outputs.
 */
void ADC_Acquisition_Init(void)
{
    ADC_GPIO_Init();

    /* ADC prescaler must be /6 for 12 MHz ADC clock at PCLK2=72 MHz. */
    __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);

    ADC_ACC_INIT(&adc_regular_acc, adc_regular_sequence, ADC_SAMPLES_PER_MOTION);
    ADC_DMA_Init();
    ADC1_Init_Custom();

    /* ADC power-up calibration. */
    ADC_Check(HAL_ADCEx_Calibration_Start(&hadc1), ERROR_ADC_INIT);
}

void ADC_RegisterCurrentCallback(ADC_CurrentCallback_t callback, void *context){
	current_callback = callback;
	current_context = context;
}


/*
 * Arm the ADC. Call once after ADC_Acquisition_Init(), before the TIM1 PWM
 * outputs are enabled. Motor_PWM_Start() arms the ADC first on purpose so
 * that no trigger is missed once the counter starts running.
 */
void ADC_Acquisition_Start(void)
{
    /* Regular sequence is triggered by TIM1_CC3 once the counter runs. */
    ADC_Check(HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_regular, 4), ERROR_ADC_START);

    /* Arm injected group; conversions start on TIM1_CC4. */
    ADC_Check(HAL_ADCEx_InjectedStart_IT(&hadc1), ERROR_ADC_START);

}

/*
 * Call this after configuring TIM1 PWM, before/while starting the PWM.
 * The compare at CCR4=ARR is intended to occur at the center-aligned
 * counter peak once per full up/down cycle. Verify on the target with
 * an oscilloscope / debugger and the exact TIM1 mode.
 */
void ADC_Acquisition_StartTIM1ShuntTrigger(void)
{
    ADC_Check(HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4), ERROR_PWM_INIT);
}

/* DMA1 Channel 1 interrupt handler. */
void DMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

/* Shared ADC1/ADC2 interrupt handler. */
void ADC1_2_IRQHandler(void)
{
    HAL_ADC_IRQHandler(&hadc1);
}

/* Called after all four regular channels have been transferred. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        const uint32_t now = DWT->CYCCNT;

        /* Schlank halten (10 kHz): 4 Additionen, keine Division. */
        const bool block_done = ADC_ACC_PUSH(&adc_regular_acc, adc_regular, now);

        adc_regular_timestamp = now;
        adc_regular_sequence++;
        adc_regular_ready = 1;
        if (block_done)
        {
            MOTION_IRQ_TRIGGER();
        }
    }
}

/* Called after injected PA7 conversion. */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        uint16_t adc_shunt = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);

        adc_injected = adc_shunt;
        adc_injected_count++;

        if (current_callback != NULL)
        {
        	current_callback(adc_shunt, current_context);
        }
    }
}
