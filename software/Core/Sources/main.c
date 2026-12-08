#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

/*
 * ---------------------------------------------------------------------
 * Applikation  --  HIER ZUR COMPILE-ZEIT WAEHLEN
 * ---------------------------------------------------------------------
 * APP_VOICE_COIL_CONTROLLER: Positionsregelung der Wippe (Tauchspule, Kaskade).
 * APP_DC_MOTOR_CONTROLLER:   Vorlage fuer gewoehnlichen DC-Motor (gleiche HW).
 * APP_STEP_RESPONSE:    Sprungantwort-Messungen fuer die Reglerauslegung,
 *                       gesteuert ueber USART3 (siehe tools/step_response.py).
 * Kann auch per Compiler-Option gesetzt werden, z.B. -DAPPLICATION=2.
 */
#define APP_VOICE_COIL_CONTROLLER 1
#define APP_STEP_RESPONSE    2
#define APP_DC_MOTOR_CONTROLLER 3

#ifndef APPLICATION
#define APPLICATION APP_VOICE_COIL_CONTROLLER
#endif

#if APPLICATION == APP_VOICE_COIL_CONTROLLER
#include "application/voice_coil_controller_application.h"
typedef voice_coil_controller_application_t application_t;
#define APPLICATION_INIT   VOICE_COIL_CONTROLLER_APPLICATION_INIT
#define APPLICATION_UPDATE VOICE_COIL_CONTROLLER_APPLICATION_UPDATE
#elif APPLICATION == APP_STEP_RESPONSE
#include "application/step_response_application.h"
typedef step_response_application_t application_t;
#define APPLICATION_INIT   STEP_RESPONSE_APPLICATION_INIT
#define APPLICATION_UPDATE STEP_RESPONSE_APPLICATION_UPDATE
#elif APPLICATION == APP_DC_MOTOR_CONTROLLER
#include "application/dc_motor_controller_application.h"
typedef dc_motor_controller_application_t application_t;
#define APPLICATION_INIT   DC_MOTOR_CONTROLLER_APPLICATION_INIT
#define APPLICATION_UPDATE DC_MOTOR_CONTROLLER_APPLICATION_UPDATE
#else
#error "APPLICATION must be APP_VOICE_COIL_CONTROLLER, APP_STEP_RESPONSE or APP_DC_MOTOR_CONTROLLER"
#endif

#include "common/error_handler.h"

#include "hardware/led.h"

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL6;
    HAL_StatusTypeDef result = HAL_RCC_OscConfig(&osc);
    if (result != HAL_OK)
    {
        Error_Handler(ERROR_UNKNOWN);
        for (;;) {}
    }
 
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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

static void I2C1_Init(I2C_HandleTypeDef *hi2c)
{    
    hi2c->Instance = I2C1;
    hi2c->Init.ClockSpeed = 100000U;
    hi2c->Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c->Init.OwnAddress1 = 0U;
    hi2c->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c->Init.OwnAddress2 = 0U;
    hi2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(hi2c) != HAL_OK)
    {
        Error_Handler(ERROR_I2C_INIT);
        for (;;) {}
    }
}

int main(void)

{
    if (HAL_Init() != HAL_OK)
    {
        Error_Handler(ERROR_UNKNOWN);
    }
    SystemClock_Config();

    I2C_HandleTypeDef hi2c1 = {0};
    I2C1_Init(&hi2c1);

    LED_Init();

    application_t app;

    if (!APPLICATION_INIT(&app, &hi2c1))
    {
        Error_Handler(ERROR_UNKNOWN);
        for (;;) {}
    }

    while (1)
    {
        APPLICATION_UPDATE(&app);
    }
}
