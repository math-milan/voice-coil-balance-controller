#include "application/ui/display_controller.h"

#include <stddef.h>

#include "application/ui/display_screen_common.h"
#include "hardware/oled_display.h"

static HAL_StatusTypeDef display_controller_render(
    const display_controller_t *inst,
    const display_view_model_t *view)
{
    switch (inst->screen)
    {
        case DISPLAY_SCREEN_START:
            return DISPLAY_SCREEN_RENDER_START();
        case DISPLAY_SCREEN_CENTER_QUESTION:
            return DISPLAY_SCREEN_RENDER_CENTER_QUESTION(
                inst->center_selected_yes);
        case DISPLAY_SCREEN_CENTER_PROMPT:
            return DISPLAY_SCREEN_RENDER_CENTER_PROMPT();
        case DISPLAY_SCREEN_STATUS:
            return DISPLAY_SCREEN_STATUS_RENDER(view);
        default:
            return HAL_ERROR;
    }
}

HAL_StatusTypeDef DISPLAY_CONTROLLER_INIT(display_controller_t *inst,
                                          I2C_HandleTypeDef *hi2c)
{
    if (inst == NULL)
    {
        return HAL_ERROR;
    }

    inst->screen = DISPLAY_SCREEN_START;
    inst->last_update_tick = 0U;
    inst->last_menu_steps = 0;
    inst->pending_menu_steps = 0;
    inst->last_menu_index_count = 0U;
    inst->last_status = OLED_DISPLAY_INIT(hi2c);
    inst->initialized = (inst->last_status == HAL_OK);
    inst->dirty = true;
    inst->menu_input_initialized = false;
    inst->center_selected_yes = false;
    inst->calibration_requested = false;
    inst->button_sample_initialized = false;
    inst->button_last_sample_high = true;
    inst->button_stable_high = true;
    inst->button_change_tick = 0U;
    return inst->last_status;
}

static void display_controller_toggle_center_selection(
    display_controller_t *inst,
    int64_t menu_delta)
{
    if (menu_delta == 0)
    {
        return;
    }

    int64_t accumulated = (int64_t)inst->pending_menu_steps + menu_delta;
    const int32_t ticks_per_detent =
        DISPLAY_CONTROLLER_ENCODER_TICKS_PER_DETENT;

    while (accumulated >= ticks_per_detent)
    {
        inst->center_selected_yes = !inst->center_selected_yes;
        accumulated -= ticks_per_detent;
    }
    while (accumulated <= -ticks_per_detent)
    {
        inst->center_selected_yes = !inst->center_selected_yes;
        accumulated += ticks_per_detent;
    }

    inst->pending_menu_steps = (int32_t)accumulated;
    inst->dirty = true;
}

static void display_controller_button_pressed(display_controller_t *inst)
{
    switch (inst->screen)
    {
        case DISPLAY_SCREEN_START:
            inst->screen = DISPLAY_SCREEN_CENTER_QUESTION;
            inst->center_selected_yes = false;
            inst->pending_menu_steps = 0;
            inst->dirty = true;
            break;

        case DISPLAY_SCREEN_CENTER_QUESTION:
            if (inst->center_selected_yes)
            {
                inst->calibration_requested = true;
                inst->screen = DISPLAY_SCREEN_STATUS;
            }
            else
            {
                inst->screen = DISPLAY_SCREEN_CENTER_PROMPT;
            }
            inst->dirty = true;
            break;

        case DISPLAY_SCREEN_CENTER_PROMPT:
            inst->calibration_requested = true;
            inst->screen = DISPLAY_SCREEN_STATUS;
            inst->dirty = true;
            break;

        case DISPLAY_SCREEN_STATUS:
            inst->screen = DISPLAY_SCREEN_CENTER_PROMPT;
            inst->dirty = true;
            break;

        default:
            inst->screen = DISPLAY_SCREEN_START;
            inst->dirty = true;
            break;
    }
}

void DISPLAY_CONTROLLER_HANDLE_INPUT(display_controller_t *inst,
                                     int32_t menu_steps,
                                     bool menu_encoder_valid,
                                     uint32_t menu_index_count,
                                     bool button_level_high,
                                     uint32_t now)
{
    bool button_pressed = false;

    if ((inst == NULL) || !inst->initialized)
    {
        return;
    }

    if (menu_encoder_valid)
    {
        if ((!inst->menu_input_initialized) ||
            (menu_index_count != inst->last_menu_index_count))
        {
            inst->last_menu_steps = menu_steps;
            inst->last_menu_index_count = menu_index_count;
            inst->pending_menu_steps = 0;
            inst->menu_input_initialized = true;
        }
        else
        {
            int64_t delta = (int64_t)menu_steps -
                            (int64_t)inst->last_menu_steps;
            inst->last_menu_steps = menu_steps;

            if (inst->screen == DISPLAY_SCREEN_CENTER_QUESTION)
            {
                display_controller_toggle_center_selection(inst, delta);
            }
        }
    }

    if (!inst->button_sample_initialized)
    {
        inst->button_last_sample_high = button_level_high;
        inst->button_stable_high = button_level_high;
        inst->button_change_tick = now;
        inst->button_sample_initialized = true;
    }
    else
    {
        if (button_level_high != inst->button_last_sample_high)
        {
            inst->button_last_sample_high = button_level_high;
            inst->button_change_tick = now;
        }

        if (((now - inst->button_change_tick) >= 30U) &&
            (button_level_high != inst->button_stable_high))
        {
            inst->button_stable_high = button_level_high;
            button_pressed = !button_level_high;
        }
    }

    if (button_pressed)
    {
        display_controller_button_pressed(inst);
    }
}

void DISPLAY_CONTROLLER_UPDATE(display_controller_t *inst,
                               const display_view_model_t *view,
                               uint32_t now)
{
    if ((inst == NULL) || (view == NULL) || !inst->initialized)
    {
        return;
    }

    if (!inst->dirty &&
        ((now - inst->last_update_tick) <
         DISPLAY_CONTROLLER_UPDATE_PERIOD_MS))
    {
        return;
    }

    inst->last_status = display_controller_render(inst, view);
    inst->last_update_tick = now;
    inst->dirty = false;
}

bool DISPLAY_CONTROLLER_TAKE_CALIBRATION_REQUEST(display_controller_t *inst)
{
    bool requested;

    if (inst == NULL)
    {
        return false;
    }

    requested = inst->calibration_requested;
    inst->calibration_requested = false;
    return requested;
}

HAL_StatusTypeDef DISPLAY_CONTROLLER_GET_STATUS(
    const display_controller_t *inst)
{
    return (inst == NULL) ? HAL_ERROR : inst->last_status;
}
