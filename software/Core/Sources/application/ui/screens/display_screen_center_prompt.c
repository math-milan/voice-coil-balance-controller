#include "application/ui/display_screen_common.h"

HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_CENTER_PROMPT(void)
{
    return DISPLAY_SCREEN_RENDER_FRAME("Kalibrierung", "Wippe in Mitte",
                                       "stellen, dann OK", "[ Druecken: OK ]",
                                       "");
}
