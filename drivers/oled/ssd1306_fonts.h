#ifndef SSD1306_FONTS_H
#define SSD1306_FONTS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ssd1306.h"
#include <stddef.h>

typedef enum {
    SSD1306_FONT_5X7 = 0,
    SSD1306_FONT_8X16,
    SSD1306_FONT_16X16_CHINESE
} SSD1306_Font;

typedef struct {
    uint32_t unicode;
    uint16_t rows[16];
} SSD1306_Glyph16;

SSD1306_Status SSD1306_FontDrawUtf8(SSD1306_Handle *handle,
                                    uint8_t x, uint8_t y,
                                    const char *text, SSD1306_Font font,
                                    SSD1306_Color color);
SSD1306_Status SSD1306_FontDrawAscii(SSD1306_Handle *handle,
                                     uint8_t x, uint8_t y,
                                     const char *text, SSD1306_Font font,
                                     SSD1306_Color color);
bool SSD1306_FontAddGlyph16(const SSD1306_Glyph16 *glyph);
void SSD1306_FontClearCustomGlyphs(void);
bool SSD1306_FontHasChinese(uint32_t unicode);

#ifdef __cplusplus
}
#endif

#endif
