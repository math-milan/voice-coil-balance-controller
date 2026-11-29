#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"
#include "common/calibration.h"
#include "common/error_handler.h"
#include "controllers/current_controller.h"
#include "hardware/adc_acquisition.h"
#include "hardware/pwm.h"

#define TEST_LED_PERIOD_MS   250U
#define TEST_UPDATE_PERIOD_MS 10U

volatile uint8_t test_controller_enable;
volatile uint8_t test_ready;
volatile uint32_t test_heartbeat;
volatile int32_t test_setpoint_mA = 500;
volatile uint16_t test_shunt_raw;
volatile int32_t test_current_mA;
volatile int32_t test_current_error_mA;
volatile int32_t test_current_output;
volatile uint16_t test_pwm_ccr1;
volatile uint16_t test_pwm_ccr2;

static current_controller_t current_controller;

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.HSIState = RCC_HSI_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
    {
        Error_Handler(ERROR_UNKNOWN);
        for (;;) {}
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler(ERROR_UNKNOWN);
        for (;;) {}
    }
}

static void LED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);
}

int main(void)
{
    uint32_t last_led_tick;
    uint32_t last_update_tick;

    HAL_Init();
    SystemClock_Config();
    LED_Init();

    MX_TIM1_Init();
    Set_HalfBridge1_Duty(0U);
    Set_HalfBridge2_Duty(0U);
    ADC_Acquisition_Init();
    CURRENT_CONTROLLER_INIT(&current_controller);
    CURRENT_CONTROLLER_SET_CURRENT_INT_32(&current_controller,
                                          test_setpoint_mA);
    CURRENT_CONTROLLER_ENABLE(&current_controller, false);
    Motor_PWM_Start();

    test_ready = 1U;
    last_led_tick = HAL_GetTick();
    last_update_tick = last_led_tick;

    for (;;)
    {
        const uint32_t now = HAL_GetTick();

        if ((now - last_led_tick) >= TEST_LED_PERIOD_MS)
        {
            last_led_tick = now;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            test_heartbeat++;
        }

        if ((now - last_update_tick) >= TEST_UPDATE_PERIOD_MS)
        {
            last_update_tick = now;
            CURRENT_CONTROLLER_SET_CURRENT_INT_32(&current_controller,
                                                  test_setpoint_mA);
            CURRENT_CONTROLLER_ENABLE(&current_controller,
                                      test_controller_enable != 0U);

            test_shunt_raw = adc_injected;
            test_current_mA =
                CALIBRATION_RAW_TO_PHYSICAL(&current_controller.cal,
                                            (int32_t)test_shunt_raw);
            test_current_error_mA = current_controller.last_error;
            test_current_output = current_controller.last_output;
            test_pwm_ccr1 = (uint16_t)htim1.Instance->CCR1;
            test_pwm_ccr2 = (uint16_t)htim1.Instance->CCR2;
        }
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}
