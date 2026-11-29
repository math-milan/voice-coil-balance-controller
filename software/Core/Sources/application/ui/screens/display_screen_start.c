#include "application/ui/display_screen_common.h"

#include "hardware/oled_display.h"

HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_START(void)
{
    OLED_DISPLAY_CLEAR();
    OLED_DISPLAY_DRAW_RECTANGLE(34U, 22U, 60U, 24U);
    if (!OLED_DISPLAY_WRITE_TEXT(46U, 29U, "START"))
    {
        return HAL_ERROR;
    }

    return OLED_DISPLAY_FLUSH();
}
