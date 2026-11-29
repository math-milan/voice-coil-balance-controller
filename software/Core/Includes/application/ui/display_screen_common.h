#ifndef DISPLAY_SCREEN_COMMON_H_
#define DISPLAY_SCREEN_COMMON_H_

#include "application/ui/display_controller.h"

HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_FRAME(const char *title,
                                             const char *line_1,
                                             const char *line_2,
                                             const char *line_3,
                                             const char *line_4);
HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_START(void);
HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_CENTER_QUESTION(bool center_selected_yes);
HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_CENTER_PROMPT(void);
HAL_StatusTypeDef DISPLAY_SCREEN_STATUS_RENDER(
    const display_view_model_t *view);

#endif /* DISPLAY_SCREEN_COMMON_H_ */
