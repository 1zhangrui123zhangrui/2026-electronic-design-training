#include "ssd1306.h"

#define SSD1306_CONTROL_COMMAND 0x00U
#define SSD1306_CONTROL_DATA    0x40U

/* 5x7 glyphs: space, - . : % /, 0-9, A-Z and ?. Bit 0 is the top pixel. */
static const uint8_t font5x7[43][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00},
    {0x08, 0x08, 0x08, 0x08, 0x08},
    {0x00, 0x60, 0x60, 0x00, 0x00},
    {0x00, 0x36, 0x36, 0x00, 0x00},
    {0x63, 0x13, 0x08, 0x64, 0x63},
    {0x20, 0x10, 0x08, 0x04, 0x02},
    {0x3E, 0x51, 0x49, 0x45, 0x3E},
    {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46},
    {0x21, 0x41, 0x45, 0x4B, 0x31},
    {0x18, 0x14, 0x12, 0x7F, 0x10},
    {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30},
    {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36},
    {0x06, 0x49, 0x49, 0x29, 0x1E},
    {0x7E, 0x11, 0x11, 0x11, 0x7E},
    {0x7F, 0x49, 0x49, 0x49, 0x36},
    {0x3E, 0x41, 0x41, 0x41, 0x22},
    {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41},
    {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A},
    {0x7F, 0x08, 0x08, 0x08, 0x7F},
    {0x00, 0x41, 0x7F, 0x41, 0x00},
    {0x20, 0x40, 0x41, 0x3F, 0x01},
    {0x7F, 0x08, 0x14, 0x22, 0x41},
    {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    {0x7F, 0x04, 0x08, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E},
    {0x7F, 0x09, 0x09, 0x09, 0x06},
    {0x3E, 0x41, 0x51, 0x21, 0x5E},
    {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31},
    {0x01, 0x01, 0x7F, 0x01, 0x01},
    {0x3F, 0x40, 0x40, 0x40, 0x3F},
    {0x1F, 0x20, 0x40, 0x20, 0x1F},
    {0x3F, 0x40, 0x38, 0x40, 0x3F},
    {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07},
    {0x61, 0x51, 0x49, 0x45, 0x43},
    {0x02, 0x01, 0x51, 0x09, 0x06}
};

static SSD1306_Status SSD1306_Send(SSD1306_Handle *handle,
                                   uint8_t *data, uint16_t length)
{
    return HAL_I2C_Master_Transmit(handle->config.i2c,
                                   (uint16_t)(handle->config.address_7bit << 1U),
                                   data, length, handle->config.timeout_ms) == HAL_OK
               ? SSD1306_OK : SSD1306_ERROR_HAL;
}

static SSD1306_Status SSD1306_SendCommands(SSD1306_Handle *handle,
                                           const uint8_t *commands,
                                           uint8_t count)
{
    uint8_t packet[32];
    uint32_t i;
    if (count == 0U || count + 1U > sizeof(packet)) return SSD1306_ERROR_PARAM;
    packet[0] = SSD1306_CONTROL_COMMAND;
    for (i = 0U; i < count; ++i) packet[i + 1U] = commands[i];
    return SSD1306_Send(handle, packet, (uint16_t)(count + 1U));
}

static const uint8_t *SSD1306_GetGlyph(char character)
{
    if (character >= 'a' && character <= 'z')
        character = (char)(character - 'a' + 'A');
    if (character >= '0' && character <= '9') return font5x7[6U + (uint8_t)(character - '0')];
    if (character >= 'A' && character <= 'Z') return font5x7[16U + (uint8_t)(character - 'A')];
    switch (character) {
    case ' ': return font5x7[0];
    case '-': return font5x7[1];
    case '.': return font5x7[2];
    case ':': return font5x7[3];
    case '%': return font5x7[4];
    case '/': return font5x7[5];
    default: return font5x7[42];
    }
}

SSD1306_Status SSD1306_Init(SSD1306_Handle *handle,
                            const SSD1306_Config *config)
{
    uint8_t commands[] = {
        0xAEU, 0xD5U, 0x80U, 0xA8U, 0x3FU, 0xD3U, 0x00U, 0x40U,
        0x8DU, 0x14U, 0x20U, 0x02U, 0xA1U, 0xC8U, 0xDAU, 0x12U,
        0x81U, 0x7FU, 0xD9U, 0xF1U, 0xDBU, 0x40U, 0xA4U, 0xA6U,
        0x2EU, 0xAFU
    };
    if (handle == NULL || config == NULL) return SSD1306_ERROR_NULL;
    if (config->i2c == NULL || config->i2c->Instance == NULL ||
        config->address_7bit > 0x7FU || config->timeout_ms == 0U ||
        (config->rotation != SSD1306_ROTATION_0 &&
         config->rotation != SSD1306_ROTATION_180)) return SSD1306_ERROR_PARAM;

    handle->config = *config;
    handle->initialized = false;
    handle->cursor_x = handle->cursor_y = 0U;
    HAL_Delay(100U);
    if (HAL_I2C_IsDeviceReady(config->i2c,
                              (uint16_t)(config->address_7bit << 1U),
                              3U, config->timeout_ms) != HAL_OK) return SSD1306_ERROR_HAL;
    if (config->rotation == SSD1306_ROTATION_180) {
        commands[12] = 0xA0U;
        commands[13] = 0xC0U;
    }
    if (SSD1306_SendCommands(handle, commands, (uint8_t)sizeof(commands)) != SSD1306_OK)
        return SSD1306_ERROR_HAL;
    handle->initialized = true;
    SSD1306_Fill(handle, SSD1306_COLOR_BLACK);
    if (SSD1306_UpdateScreen(handle) != SSD1306_OK) {
        handle->initialized = false;
        return SSD1306_ERROR_HAL;
    }
    return SSD1306_OK;
}

bool SSD1306_IsReady(const SSD1306_Handle *handle)
{
    if (handle == NULL || !handle->initialized) return false;
    return HAL_I2C_IsDeviceReady(handle->config.i2c,
                                 (uint16_t)(handle->config.address_7bit << 1U),
                                 2U, handle->config.timeout_ms) == HAL_OK;
}

SSD1306_Status SSD1306_SetDisplayOn(SSD1306_Handle *handle, bool on)
{
    uint8_t command = on ? 0xAFU : 0xAEU;
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    return SSD1306_SendCommands(handle, &command, 1U);
}

SSD1306_Status SSD1306_SetContrast(SSD1306_Handle *handle, uint8_t contrast)
{
    uint8_t commands[2] = {0x81U, contrast};
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    return SSD1306_SendCommands(handle, commands, 2U);
}

SSD1306_Status SSD1306_SetHardwareInvert(SSD1306_Handle *handle, bool invert)
{
    uint8_t command = invert ? 0xA7U : 0xA6U;
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    return SSD1306_SendCommands(handle, &command, 1U);
}

void SSD1306_Fill(SSD1306_Handle *handle, SSD1306_Color color)
{
    uint32_t i;
    uint8_t value;
    if (handle == NULL) return;
    if (color == SSD1306_COLOR_INVERT) {
        for (i = 0U; i < SSD1306_BUFFER_SIZE; ++i) handle->buffer[i] ^= 0xFFU;
        return;
    }
    value = color == SSD1306_COLOR_WHITE ? 0xFFU : 0x00U;
    for (i = 0U; i < SSD1306_BUFFER_SIZE; ++i) handle->buffer[i] = value;
}

SSD1306_Status SSD1306_UpdateScreen(SSD1306_Handle *handle)
{
    uint8_t page;
    uint8_t packet[SSD1306_WIDTH + 1U];
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    packet[0] = SSD1306_CONTROL_DATA;
    for (page = 0U; page < SSD1306_HEIGHT / 8U; ++page) {
        uint8_t commands[3] = {(uint8_t)(0xB0U + page), 0x00U, 0x10U};
        uint32_t column;
        if (SSD1306_SendCommands(handle, commands, 3U) != SSD1306_OK)
            return SSD1306_ERROR_HAL;
        for (column = 0U; column < SSD1306_WIDTH; ++column)
            packet[column + 1U] = handle->buffer[(uint32_t)page * SSD1306_WIDTH + column];
        if (SSD1306_Send(handle, packet, (uint16_t)sizeof(packet)) != SSD1306_OK)
            return SSD1306_ERROR_HAL;
    }
    return SSD1306_OK;
}

void SSD1306_DrawPixel(SSD1306_Handle *handle, int16_t x, int16_t y,
                       SSD1306_Color color)
{
    uint32_t index;
    uint8_t mask;
    if (handle == NULL || x < 0 || y < 0 ||
        x >= (int16_t)SSD1306_WIDTH || y >= (int16_t)SSD1306_HEIGHT) return;
    index = (uint32_t)x + ((uint32_t)y / 8U) * SSD1306_WIDTH;
    mask = (uint8_t)(1U << ((uint32_t)y & 7U));
    if (color == SSD1306_COLOR_WHITE) handle->buffer[index] |= mask;
    else if (color == SSD1306_COLOR_BLACK) handle->buffer[index] &= (uint8_t)~mask;
    else handle->buffer[index] ^= mask;
}

static int16_t SSD1306_Abs16(int16_t value) { return value < 0 ? (int16_t)-value : value; }

void SSD1306_DrawLine(SSD1306_Handle *handle, int16_t x0, int16_t y0,
                      int16_t x1, int16_t y1, SSD1306_Color color)
{
    int16_t dx = SSD1306_Abs16((int16_t)(x1 - x0));
    int16_t sx = x0 < x1 ? 1 : -1;
    int16_t dy = (int16_t)-SSD1306_Abs16((int16_t)(y1 - y0));
    int16_t sy = y0 < y1 ? 1 : -1;
    int16_t error = (int16_t)(dx + dy);
    while (true) {
        int16_t twice;
        SSD1306_DrawPixel(handle, x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        twice = (int16_t)(2 * error);
        if (twice >= dy) { error = (int16_t)(error + dy); x0 = (int16_t)(x0 + sx); }
        if (twice <= dx) { error = (int16_t)(error + dx); y0 = (int16_t)(y0 + sy); }
    }
}

void SSD1306_DrawRectangle(SSD1306_Handle *handle, int16_t x, int16_t y,
                           uint16_t width, uint16_t height,
                           SSD1306_Color color)
{
    int16_t right, bottom;
    if (width == 0U || height == 0U) return;
    right = (int16_t)(x + (int16_t)width - 1);
    bottom = (int16_t)(y + (int16_t)height - 1);
    SSD1306_DrawLine(handle, x, y, right, y, color);
    SSD1306_DrawLine(handle, x, bottom, right, bottom, color);
    SSD1306_DrawLine(handle, x, y, x, bottom, color);
    SSD1306_DrawLine(handle, right, y, right, bottom, color);
}

void SSD1306_FillRectangle(SSD1306_Handle *handle, int16_t x, int16_t y,
                           uint16_t width, uint16_t height,
                           SSD1306_Color color)
{
    uint32_t row, column;
    for (row = 0U; row < height; ++row)
        for (column = 0U; column < width; ++column)
            SSD1306_DrawPixel(handle, (int16_t)(x + (int16_t)column),
                              (int16_t)(y + (int16_t)row), color);
}

void SSD1306_SetCursor(SSD1306_Handle *handle, uint8_t x, uint8_t y)
{
    if (handle == NULL) return;
    handle->cursor_x = x;
    handle->cursor_y = y;
}

SSD1306_Status SSD1306_WriteChar(SSD1306_Handle *handle, char character,
                                 uint8_t scale, SSD1306_Color color)
{
    const uint8_t *glyph;
    uint32_t column, row, sx, sy;
    SSD1306_Color background;
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (scale == 0U || scale > 4U ||
        (uint16_t)handle->cursor_x + 6U * scale > SSD1306_WIDTH ||
        (uint16_t)handle->cursor_y + 8U * scale > SSD1306_HEIGHT)
        return SSD1306_ERROR_PARAM;
    glyph = SSD1306_GetGlyph(character);
    background = color == SSD1306_COLOR_BLACK ? SSD1306_COLOR_WHITE : SSD1306_COLOR_BLACK;
    for (column = 0U; column < 6U; ++column) {
        uint8_t bits = column < 5U ? glyph[column] : 0U;
        for (row = 0U; row < 8U; ++row) {
            SSD1306_Color pixel = (bits & (1U << row)) != 0U ? color : background;
            for (sx = 0U; sx < scale; ++sx)
                for (sy = 0U; sy < scale; ++sy)
                    SSD1306_DrawPixel(handle,
                        (int16_t)(handle->cursor_x + column * scale + sx),
                        (int16_t)(handle->cursor_y + row * scale + sy), pixel);
        }
    }
    handle->cursor_x = (uint8_t)(handle->cursor_x + 6U * scale);
    return SSD1306_OK;
}

SSD1306_Status SSD1306_WriteString(SSD1306_Handle *handle, const char *text,
                                   uint8_t scale, SSD1306_Color color)
{
    if (handle == NULL || text == NULL) return SSD1306_ERROR_NULL;
    while (*text != '\0') {
        SSD1306_Status status;
        if (*text == '\n') {
            handle->cursor_x = 0U;
            handle->cursor_y = (uint8_t)(handle->cursor_y + 8U * scale);
            ++text;
            continue;
        }
        status = SSD1306_WriteChar(handle, *text++, scale, color);
        if (status != SSD1306_OK) return status;
    }
    return SSD1306_OK;
}
