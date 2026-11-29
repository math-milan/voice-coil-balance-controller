#ifndef OLED_DISPLAY_H_
#define OLED_DISPLAY_H_

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef OLED_DISPLAY_INIT(I2C_HandleTypeDef *hi2c);
void OLED_DISPLAY_CLEAR(void);
bool OLED_DISPLAY_WRITE_TEXT(uint8_t x, uint8_t y, const char *text);
void OLED_DISPLAY_DRAW_RECTANGLE(uint16_t x, uint16_t y,
                                 uint16_t width, uint16_t height);
HAL_StatusTypeDef OLED_DISPLAY_FLUSH(void);

#ifdef __cplusplus
}
#endif

#endif /* OLED_DISPLAY_H_ */
