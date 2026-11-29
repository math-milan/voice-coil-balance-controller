#include "application/ui/display_screen_common.h"

#include <stdbool.h>

#include "hardware/oled_display.h"

HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_FRAME(const char *title,
                                             const char *line_1,
                                             const char *line_2,
                                             const char *line_3,
                                             const char *line_4)
{
    bool text_ok;

    OLED_DISPLAY_CLEAR();
    text_ok = OLED_DISPLAY_WRITE_TEXT(0U, 0U, title);
    text_ok = OLED_DISPLAY_WRITE_TEXT(0U, 13U, line_1) && text_ok;
    text_ok = OLED_DISPLAY_WRITE_TEXT(0U, 25U, line_2) && text_ok;
    text_ok = OLED_DISPLAY_WRITE_TEXT(0U, 37U, line_3) && text_ok;
    text_ok = OLED_DISPLAY_WRITE_TEXT(0U, 49U, line_4) && text_ok;

    if (!text_ok)
    {
        return HAL_ERROR;
    }

    return OLED_DISPLAY_FLUSH();
}

