#ifndef DISPLAY_CONTROLLER_H_
#define DISPLAY_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/sensor_controller.h"
#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    DISPLAY_SCREEN_START = 0,
    DISPLAY_SCREEN_CENTER_QUESTION,
    DISPLAY_SCREEN_CENTER_PROMPT,
    DISPLAY_SCREEN_STATUS
} display_screen_t;

typedef struct
{
    sensor_data_t sensors;
} display_view_model_t;

typedef struct
{
    display_screen_t screen;
    uint32_t last_update_tick;
    HAL_StatusTypeDef last_status;
    int32_t last_menu_steps;
    int32_t pending_menu_steps;
    uint32_t last_menu_index_count;
    bool initialized;
    bool dirty;
    bool menu_input_initialized;
    bool center_selected_yes;
    bool calibration_requested;
    bool button_sample_initialized;
    bool button_last_sample_high;
    bool button_stable_high;
    uint32_t button_change_tick;
} display_controller_t;

#define DISPLAY_CONTROLLER_UPDATE_PERIOD_MS (500U)
/* TIM3 is configured in quadrature x4 mode. */
#define DISPLAY_CONTROLLER_ENCODER_TICKS_PER_DETENT (4)

/* Initializes the start screen over the already-initialized I2C1 handle. */
HAL_StatusTypeDef DISPLAY_CONTROLLER_INIT(display_controller_t *inst,
                                          I2C_HandleTypeDef *hi2c);
/* Handles a debounced button event and quadrature encoder position. */
void DISPLAY_CONTROLLER_HANDLE_INPUT(display_controller_t *inst,
                                     int32_t menu_steps,
                                     bool menu_encoder_valid,
                                     uint32_t menu_index_count,
                                     bool button_level_high,
                                     uint32_t now);
/* Renders a changed screen immediately; otherwise refreshes at 2 Hz. */
void DISPLAY_CONTROLLER_UPDATE(display_controller_t *inst,
                               const display_view_model_t *view,
                               uint32_t now);
bool DISPLAY_CONTROLLER_TAKE_CALIBRATION_REQUEST(display_controller_t *inst);
HAL_StatusTypeDef DISPLAY_CONTROLLER_GET_STATUS(
    const display_controller_t *inst);

#ifdef __cplusplus
}
#endif

#endif /* DISPLAY_CONTROLLER_H_ */
