#include "hardware/gpio_irq.h"

#define GPIO_IRQ_NUM_LINES  16U

typedef struct
{
    GPIO_TypeDef  *port;
    volatile bool *state;
} GpioIrq_Slot_t;

static GpioIrq_Slot_t s_slots[GPIO_IRQ_NUM_LINES];   /* Index = Pin-Nummer */

static uint32_t pin_to_index(uint16_t pin)
{
    uint32_t idx = 0U;
    while ((idx < GPIO_IRQ_NUM_LINES) && (((uint32_t)pin >> idx) != 1U))
    {
        idx++;
    }
    return idx;   /* 16 = ungueltig */
}

static IRQn_Type index_to_irqn(uint32_t idx)
{
    IRQn_Type irqn;
    if (idx <= 4U)      { irqn = (IRQn_Type)((uint32_t)EXTI0_IRQn + idx); }
    else if (idx <= 9U) { irqn = EXTI9_5_IRQn; }
    else                { irqn = EXTI15_10_IRQn; }
    return irqn;
}

static void enable_port_clock(const GPIO_TypeDef *port)
{
    if      (port == GPIOA) { __HAL_RCC_GPIOA_CLK_ENABLE(); }
    else if (port == GPIOB) { __HAL_RCC_GPIOB_CLK_ENABLE(); }
    else if (port == GPIOC) { __HAL_RCC_GPIOC_CLK_ENABLE(); }
    else if (port == GPIOD) { __HAL_RCC_GPIOD_CLK_ENABLE(); }
    else { /* nicht benoetigt */ }
}

bool GpioIrq_Init(GPIO_TypeDef *port, uint16_t pin, uint32_t pull,
                  uint32_t nvic_prio, volatile bool *state_out)
{
    bool ok = false;
    const uint32_t idx = pin_to_index(pin);

    if ((port != NULL) && (state_out != NULL) &&
        (idx < GPIO_IRQ_NUM_LINES) && (s_slots[idx].state == NULL))
    {
        GPIO_InitTypeDef gi = {0};

        enable_port_clock(port);

        gi.Pin  = pin;
        gi.Mode = GPIO_MODE_IT_RISING_FALLING;
        gi.Pull = pull;
        HAL_GPIO_Init(port, &gi);

        s_slots[idx].port  = port;
        s_slots[idx].state = state_out;
        *state_out = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET);

        HAL_NVIC_SetPriority(index_to_irqn(idx), nvic_prio, 0U);
        HAL_NVIC_EnableIRQ(index_to_irqn(idx));

        ok = true;
    }
    return ok;
}

/* Ueberschreibt die __weak-Funktion der HAL */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    const uint32_t idx = pin_to_index(GPIO_Pin);

    if ((idx < GPIO_IRQ_NUM_LINES) && (s_slots[idx].state != NULL))
    {
        *s_slots[idx].state =
            (HAL_GPIO_ReadPin(s_slots[idx].port, GPIO_Pin) == GPIO_PIN_SET);
    }
}

void EXTI1_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);
}