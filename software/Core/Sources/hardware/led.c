#include "hardware/led.h"
#include "hardware/gpio_pins.h"

void LED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA10 drives the status LED active low; initialize it off. */
    HAL_GPIO_WritePin(GPIO_PIN_STATUS_LED_PORT, GPIO_PIN_STATUS_LED, GPIO_PIN_SET);

    gpio.Pin   = GPIO_PIN_STATUS_LED;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIO_PIN_STATUS_LED_PORT, &gpio);
}

void LED_On(void)
{
    HAL_GPIO_WritePin(GPIO_PIN_STATUS_LED_PORT, GPIO_PIN_STATUS_LED, GPIO_PIN_RESET);
}


void LED_Off(void)
{
    HAL_GPIO_WritePin(GPIO_PIN_STATUS_LED_PORT, GPIO_PIN_STATUS_LED, GPIO_PIN_SET);
}

void LED_Toggle(void)
{
    HAL_GPIO_TogglePin(GPIO_PIN_STATUS_LED_PORT, GPIO_PIN_STATUS_LED);
}
