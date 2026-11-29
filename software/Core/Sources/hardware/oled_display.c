#include "hardware/oled_display.h"

#include <stdbool.h>

#include "ssd1306.h"

static bool oled_display_initialized;

HAL_StatusTypeDef OLED_DISPLAY_INIT(I2C_HandleTypeDef *hi2c)
{
    oled_display_initialized = false;

    if ((hi2c == NULL) || (hi2c->Instance != I2C1) ||
        (hi2c->State != HAL_I2C_STATE_READY))
    {
        return HAL_ERROR;
    }

    if (SSD1306_Init(hi2c) == 0U)
    {
        return SSD1306_GetLastI2CStatus();
    }

    oled_display_initialized = true;
    return HAL_OK;
}

void OLED_DISPLAY_CLEAR(void)
{
    SSD1306_Fill(SSD1306_COLOR_BLACK);
}

bool OLED_DISPLAY_WRITE_TEXT(uint8_t x, uint8_t y, const char *text)
{
    if ((!oled_display_initialized) || (text == NULL))
    {
        return false;
    }

    SSD1306_GotoXY(x, y);
    return SSD1306_Puts(text, &Font_7x10, SSD1306_COLOR_WHITE) == '\0';
}

void OLED_DISPLAY_DRAW_RECTANGLE(uint16_t x, uint16_t y,
                                 uint16_t width, uint16_t height)
{
    if (oled_display_initialized)
    {
        SSD1306_DrawRectangle(x, y, width, height, SSD1306_COLOR_WHITE);
    }
}

HAL_StatusTypeDef OLED_DISPLAY_FLUSH(void)
{
    if (!oled_display_initialized)
    {
        return HAL_ERROR;
    }

    SSD1306_UpdateScreen();
    return SSD1306_GetLastI2CStatus();
}
