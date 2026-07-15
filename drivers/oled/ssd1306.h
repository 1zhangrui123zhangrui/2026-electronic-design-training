#ifndef SSD1306_H
#define SSD1306_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define SSD1306_WIDTH 128U
#define SSD1306_HEIGHT 64U
#define SSD1306_BUFFER_SIZE (SSD1306_WIDTH * SSD1306_HEIGHT / 8U)
#define SSD1306_DEFAULT_ADDRESS 0x3CU

typedef enum {
    SSD1306_OK = 0,
    SSD1306_ERROR_NULL,
    SSD1306_ERROR_PARAM,
    SSD1306_ERROR_STATE,
    SSD1306_ERROR_HAL
} SSD1306_Status;

typedef enum {
    SSD1306_COLOR_BLACK = 0,
    SSD1306_COLOR_WHITE,
    SSD1306_COLOR_INVERT
} SSD1306_Color;

typedef enum {
    SSD1306_ROTATION_0 = 0,
    SSD1306_ROTATION_180
} SSD1306_Rotation;

typedef struct {
    I2C_HandleTypeDef *i2c;
    uint8_t address_7bit;
    uint32_t timeout_ms;
    SSD1306_Rotation rotation;
} SSD1306_Config;

typedef struct {
    SSD1306_Config config;
    uint8_t buffer[SSD1306_BUFFER_SIZE];
    uint8_t cursor_x;
    uint8_t cursor_y;
    bool initialized;
} SSD1306_Handle;

SSD1306_Status SSD1306_Init(SSD1306_Handle *handle,
                            const SSD1306_Config *config);
bool SSD1306_IsReady(const SSD1306_Handle *handle);
SSD1306_Status SSD1306_SetDisplayOn(SSD1306_Handle *handle, bool on);
SSD1306_Status SSD1306_SetContrast(SSD1306_Handle *handle, uint8_t contrast);
SSD1306_Status SSD1306_SetHardwareInvert(SSD1306_Handle *handle, bool invert);

void SSD1306_Fill(SSD1306_Handle *handle, SSD1306_Color color);
SSD1306_Status SSD1306_UpdateScreen(SSD1306_Handle *handle);
void SSD1306_DrawPixel(SSD1306_Handle *handle, int16_t x, int16_t y,
                       SSD1306_Color color);
void SSD1306_DrawLine(SSD1306_Handle *handle, int16_t x0, int16_t y0,
                      int16_t x1, int16_t y1, SSD1306_Color color);
void SSD1306_DrawRectangle(SSD1306_Handle *handle, int16_t x, int16_t y,
                           uint16_t width, uint16_t height,
                           SSD1306_Color color);
void SSD1306_FillRectangle(SSD1306_Handle *handle, int16_t x, int16_t y,
                           uint16_t width, uint16_t height,
                           SSD1306_Color color);

void SSD1306_SetCursor(SSD1306_Handle *handle, uint8_t x, uint8_t y);
SSD1306_Status SSD1306_WriteChar(SSD1306_Handle *handle, char character,
                                 uint8_t scale, SSD1306_Color color);
SSD1306_Status SSD1306_WriteString(SSD1306_Handle *handle, const char *text,
                                   uint8_t scale, SSD1306_Color color);

#ifdef __cplusplus
}
#endif

#endif
