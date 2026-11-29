#include "application/ui/display_screen_common.h"

HAL_StatusTypeDef DISPLAY_SCREEN_RENDER_CENTER_QUESTION(
    bool center_selected_yes)
{
    const char *yes = center_selected_yes ? "> Ja" : "  Ja";
    const char *no = center_selected_yes ? "  Nein" : "> Nein";

    return DISPLAY_SCREEN_RENDER_FRAME("Kalibrierung", "Wippe mittig?",
                                       yes, no, "Drehen / Druecken");
}
