/*
 * motion_irq.c
 *
 * Software-Interrupt fuer den Motion-Takt, siehe motion_irq.h.
 */

#include "hardware/motion_irq.h"

#include <stddef.h>

#include "stm32f1xx_hal.h"
#include "controllers/motion_timing_config.h"

#define MOTION_IRQn SPI2_IRQn

static motion_irq_callback_t motion_callback = NULL;
static void *motion_context = NULL;
static volatile uint32_t motion_irq_count = 0U;

void MOTION_IRQ_INIT(motion_irq_callback_t callback, void *context)
{
    HAL_NVIC_DisableIRQ(MOTION_IRQn);
    motion_callback = callback;
    motion_context = context;
    HAL_NVIC_ClearPendingIRQ(MOTION_IRQn);
    HAL_NVIC_SetPriority(MOTION_IRQn, MOTION_IRQ_PRIORITY, 0U);
    HAL_NVIC_EnableIRQ(MOTION_IRQn);
}

void MOTION_IRQ_TRIGGER(void)
{
    /* Ist der Interrupt noch anhaengig (letzter Takt noch nicht gelaufen),
     * bleibt es bei einem Aufruf; der Motion-Takt erkennt den
     * uebersprungenen Block am Blockzaehler. */
    NVIC_SetPendingIRQ(MOTION_IRQn);
}

uint32_t MOTION_IRQ_COUNT(void)
{
    return motion_irq_count;
}

void SPI2_IRQHandler(void)
{
    motion_irq_count++;
    if (motion_callback != NULL)
    {
        motion_callback(motion_context);
    }
}
