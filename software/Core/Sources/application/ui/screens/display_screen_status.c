#include "application/ui/display_controller.h"
#include "application/ui/display_screen_common.h"

#include <stdio.h>

HAL_StatusTypeDef DISPLAY_SCREEN_STATUS_RENDER(
    const display_view_model_t *view)
{
    char line_1[18];
    char line_2[18];
    char line_3[18];
    char line_4[18];

    (void)snprintf(line_1, sizeof(line_1), "I:%ldmA",
                   (long)view->sensors.current_mA);
    (void)snprintf(line_2, sizeof(line_2), "Winkel:%ldmdeg",
                   (long)view->sensors.angle_mdeg);
    (void)snprintf(line_3, sizeof(line_3), "Bus:%ldmV",
                   (long)view->sensors.vbus_mV);
    (void)snprintf(line_4, sizeof(line_4), "PT:%ldcdeg",
                   (long)view->sensors.pt1000_temperature_cdeg);

    return DISPLAY_SCREEN_RENDER_FRAME("Status", line_1, line_2,
                                       line_3, line_4);
}
