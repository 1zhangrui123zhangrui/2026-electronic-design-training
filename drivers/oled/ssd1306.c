#include "ssd1306.h"

#include <string.h>

#define SSD1306_CONTROL_COMMAND 0x00U
#define SSD1306_CONTROL_DATA    0x40U

/* 5x7 glyphs: space, - . : % /, 0-9, A-Z and ?. Bit 0 is top. */
static const uint8_t font5x7[43][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, {0x08, 0x08, 0x08, 0x08, 0x08},
    {0x00, 0x60, 0x60, 0x00, 0x00}, {0x00, 0x36, 0x36, 0x00, 0x00},
    {0x63, 0x13, 0x08, 0x64, 0x63}, {0x20, 0x10, 0x08, 0x04, 0x02},
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31},
    {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E},
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36},
    {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F},
    {0x00, 0x41, 0x7F, 0x41, 0x00}, {0x20, 0x40, 0x41, 0x3F, 0x01},
    {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 0x09, 0x09, 0x09, 0x06},
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01},
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F},
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43},
    {0x02, 0x01, 0x51, 0x09, 0x06}
};

static bool SSD1306_TransferActive(const SSD1306_Handle *handle)
{
    return handle->transfer_state == SSD1306_TRANSFER_PAGE_COMMAND ||
           handle->transfer_state == SSD1306_TRANSFER_PAGE_DATA;
}

static uint8_t SSD1306_ComputeDirtyPages(const SSD1306_Handle *handle)
{
    uint8_t dirty = 0U;
    uint8_t page;

    for (page = 0U; page < SSD1306_PAGE_COUNT; ++page) {
        if (memcmp(&handle->buffer[(uint32_t)page * SSD1306_WIDTH],
                   &handle->displayed_frame[(uint32_t)page * SSD1306_WIDTH],
                   SSD1306_WIDTH) != 0) {
            dirty |= (uint8_t)(1U << page);
        }
    }
    return dirty;
}

static bool SSD1306_FindNextDirtyPage(const SSD1306_Handle *handle,
                                      uint8_t *page)
{
    uint8_t candidate;

    for (candidate = *page; candidate < SSD1306_PAGE_COUNT; ++candidate) {
        if ((handle->dirty_pages & (uint8_t)(1U << candidate)) != 0U) {
            *page = candidate;
            return true;
        }
    }
    return false;
}

static SSD1306_Status SSD1306_SendBlocking(SSD1306_Handle *handle,
                                           uint8_t *data,
                                           uint16_t length)
{
    return HAL_I2C_Master_Transmit(handle->config.i2c,
                                   (uint16_t)(handle->config.address_7bit << 1U),
                                   data, length, handle->config.timeout_ms) == HAL_OK
               ? SSD1306_OK : SSD1306_ERROR_HAL;
}

static SSD1306_Status SSD1306_SendCommandsBlocking(SSD1306_Handle *handle,
                                                   const uint8_t *commands,
                                                   uint8_t count)
{
    uint8_t packet[32];
    uint32_t i;
    if (count == 0U || count + 1U > sizeof(packet)) return SSD1306_ERROR_PARAM;
    packet[0] = SSD1306_CONTROL_COMMAND;
    for (i = 0U; i < count; ++i) packet[i + 1U] = commands[i];
    return SSD1306_SendBlocking(handle, packet, (uint16_t)(count + 1U));
}

static SSD1306_Status SSD1306_ClearPanelRamBlocking(SSD1306_Handle *handle)
{
    uint8_t page;
    uint8_t packet[SSD1306_WIDTH + 1U] = {SSD1306_CONTROL_DATA};
    for (page = 0U; page < SSD1306_PAGE_COUNT; ++page) {
        uint8_t commands[3] = {(uint8_t)(0xB0U + page), 0x00U, 0x10U};
        if (SSD1306_SendCommandsBlocking(handle, commands, 3U) != SSD1306_OK ||
            SSD1306_SendBlocking(handle, packet, (uint16_t)sizeof(packet)) != SSD1306_OK)
            return SSD1306_ERROR_HAL;
    }
    return SSD1306_OK;
}

static const uint8_t *SSD1306_GetGlyph(char character)
{
    if (character >= 'a' && character <= 'z')
        character = (char)(character - 'a' + 'A');
    if (character >= '0' && character <= '9')
        return font5x7[6U + (uint8_t)(character - '0')];
    if (character >= 'A' && character <= 'Z')
        return font5x7[16U + (uint8_t)(character - 'A')];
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

static void SSD1306_ReportError(SSD1306_Handle *handle, SSD1306_Status error)
{
    handle->last_error = error;
    handle->hal_error_code = HAL_I2C_GetError(handle->config.i2c);
    ++handle->failed_updates;
    handle->transfer_state = SSD1306_TRANSFER_ERROR;
    handle->refresh_pending = true;
    if (handle->error_callback != NULL)
        handle->error_callback(handle, error, handle->callback_context);
}

static SSD1306_Status SSD1306_StartPageCommandDma(SSD1306_Handle *handle)
{
    handle->dma_packet[0] = SSD1306_CONTROL_COMMAND;
    handle->dma_packet[1] = (uint8_t)(0xB0U + handle->transfer_page);
    handle->dma_packet[2] = 0x00U;
    handle->dma_packet[3] = 0x10U;
    handle->transfer_state = SSD1306_TRANSFER_PAGE_COMMAND;
    handle->transfer_started_ms = HAL_GetTick();
    if (HAL_I2C_Master_Transmit_DMA(
            handle->config.i2c,
            (uint16_t)(handle->config.address_7bit << 1U),
            handle->dma_packet, 4U) != HAL_OK) {
        SSD1306_ReportError(handle, SSD1306_ERROR_HAL);
        return SSD1306_ERROR_HAL;
    }
    return SSD1306_OK;
}

static SSD1306_Status SSD1306_StartPageDataDma(SSD1306_Handle *handle)
{
    uint32_t offset = (uint32_t)handle->transfer_page * SSD1306_WIDTH;
    handle->dma_packet[0] = SSD1306_CONTROL_DATA;
    memcpy(&handle->dma_packet[1], &handle->transfer_frame[offset], SSD1306_WIDTH);
    handle->transfer_state = SSD1306_TRANSFER_PAGE_DATA;
    handle->transfer_started_ms = HAL_GetTick();
    if (HAL_I2C_Master_Transmit_DMA(
            handle->config.i2c,
            (uint16_t)(handle->config.address_7bit << 1U),
            handle->dma_packet, (uint16_t)sizeof(handle->dma_packet)) != HAL_OK) {
        SSD1306_ReportError(handle, SSD1306_ERROR_HAL);
        return SSD1306_ERROR_HAL;
    }
    return SSD1306_OK;
}

static SSD1306_Status SSD1306_BeginUpdate(SSD1306_Handle *handle)
{
    uint8_t page;
    uint8_t first_page = 0U;

    handle->dirty_pages = SSD1306_ComputeDirtyPages(handle);
    handle->dirty_page_count = 0U;
    for (page = 0U; page < SSD1306_PAGE_COUNT; ++page) {
        if ((handle->dirty_pages & (uint8_t)(1U << page)) != 0U)
            ++handle->dirty_page_count;
    }
    if (handle->dirty_pages == 0U) {
        handle->update_complete = true;
        handle->last_error = SSD1306_OK;
        ++handle->completed_updates;
        return SSD1306_OK;
    }

    memcpy(handle->transfer_frame, handle->buffer, SSD1306_BUFFER_SIZE);
    (void)SSD1306_FindNextDirtyPage(handle, &first_page);
    handle->transfer_page = first_page;
    handle->update_complete = false;
    handle->last_error = SSD1306_OK;
    handle->hal_error_code = HAL_I2C_ERROR_NONE;
    return SSD1306_StartPageCommandDma(handle);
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
        config->address_7bit == 0U || config->address_7bit > 0x7FU ||
        config->timeout_ms == 0U ||
        (config->rotation != SSD1306_ROTATION_0 &&
         config->rotation != SSD1306_ROTATION_180)) return SSD1306_ERROR_PARAM;

    memset(handle, 0, sizeof(*handle));
    handle->config = *config;
    if (handle->config.dma_timeout_ms == 0U) handle->config.dma_timeout_ms = 100U;
    if (handle->config.max_recovery_attempts == 0U) handle->config.max_recovery_attempts = 3U;
    handle->transfer_state = SSD1306_TRANSFER_IDLE;
    handle->last_error = SSD1306_OK;
    handle->hal_error_code = HAL_I2C_ERROR_NONE;
    HAL_Delay(100U);
    if (HAL_I2C_IsDeviceReady(config->i2c,
                              (uint16_t)(config->address_7bit << 1U),
                              3U, config->timeout_ms) != HAL_OK)
        return SSD1306_ERROR_HAL;
    if (config->rotation == SSD1306_ROTATION_180) {
        commands[12] = 0xA0U;
        commands[13] = 0xC0U;
    }
    if (SSD1306_SendCommandsBlocking(handle, commands,
                                     (uint8_t)sizeof(commands)) != SSD1306_OK ||
        SSD1306_ClearPanelRamBlocking(handle) != SSD1306_OK)
        return SSD1306_ERROR_HAL;
    handle->initialized = true;
    return SSD1306_OK;
}

SSD1306_Status SSD1306_DeInit(SSD1306_Handle *handle)
{
    SSD1306_Status status;
    uint8_t command = 0xAEU;
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (SSD1306_TransferActive(handle)) return SSD1306_ERROR_BUSY;
    status = SSD1306_SendCommandsBlocking(handle, &command, 1U);
    if (status == SSD1306_OK) handle->initialized = false;
    return status;
}

bool SSD1306_IsReady(const SSD1306_Handle *handle)
{
    if (handle == NULL || !handle->initialized) return false;
    return HAL_I2C_IsDeviceReady(handle->config.i2c,
                                 (uint16_t)(handle->config.address_7bit << 1U),
                                 2U, handle->config.timeout_ms) == HAL_OK;
}

static SSD1306_Status SSD1306_SendSingleCommand(SSD1306_Handle *handle,
                                                uint8_t command)
{
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (SSD1306_TransferActive(handle)) return SSD1306_ERROR_BUSY;
    if (handle->transfer_state == SSD1306_TRANSFER_ERROR) return handle->last_error;
    return SSD1306_SendCommandsBlocking(handle, &command, 1U);
}

SSD1306_Status SSD1306_SetDisplayOn(SSD1306_Handle *handle, bool on)
{
    return SSD1306_SendSingleCommand(handle, on ? 0xAFU : 0xAEU);
}

SSD1306_Status SSD1306_SetContrast(SSD1306_Handle *handle, uint8_t contrast)
{
    uint8_t commands[2] = {0x81U, contrast};
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (SSD1306_TransferActive(handle)) return SSD1306_ERROR_BUSY;
    if (handle->transfer_state == SSD1306_TRANSFER_ERROR) return handle->last_error;
    return SSD1306_SendCommandsBlocking(handle, commands, 2U);
}

SSD1306_Status SSD1306_SetHardwareInvert(SSD1306_Handle *handle, bool invert)
{
    return SSD1306_SendSingleCommand(handle, invert ? 0xA7U : 0xA6U);
}

SSD1306_Status SSD1306_StartUpdate(SSD1306_Handle *handle)
{
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (SSD1306_TransferActive(handle)) return SSD1306_ERROR_BUSY;
    if (handle->transfer_state == SSD1306_TRANSFER_ERROR) return handle->last_error;
    return SSD1306_BeginUpdate(handle);
}

SSD1306_Status SSD1306_RequestUpdate(SSD1306_Handle *handle)
{
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (handle->transfer_state == SSD1306_TRANSFER_ERROR) return handle->last_error;
    if (SSD1306_TransferActive(handle)) {
        handle->refresh_pending = true;
        return SSD1306_OK;
    }
    return SSD1306_BeginUpdate(handle);
}

bool SSD1306_IsBusy(const SSD1306_Handle *handle)
{
    return handle != NULL && SSD1306_TransferActive(handle);
}

bool SSD1306_HasPendingUpdate(const SSD1306_Handle *handle)
{
    return handle != NULL && handle->refresh_pending;
}

bool SSD1306_TakeUpdateComplete(SSD1306_Handle *handle)
{
    bool complete;
    if (handle == NULL) return false;
    complete = handle->update_complete;
    handle->update_complete = false;
    return complete;
}

SSD1306_TransferState SSD1306_GetTransferState(const SSD1306_Handle *handle)
{
    return handle == NULL ? SSD1306_TRANSFER_ERROR : handle->transfer_state;
}

SSD1306_Status SSD1306_GetLastError(const SSD1306_Handle *handle)
{
    return handle == NULL ? SSD1306_ERROR_NULL : handle->last_error;
}

uint32_t SSD1306_GetHalErrorCode(const SSD1306_Handle *handle)
{
    return handle == NULL ? HAL_I2C_ERROR_NONE : handle->hal_error_code;
}

uint32_t SSD1306_GetCompletedUpdateCount(const SSD1306_Handle *handle)
{
    return handle == NULL ? 0U : handle->completed_updates;
}

uint32_t SSD1306_GetFailedUpdateCount(const SSD1306_Handle *handle)
{
    return handle == NULL ? 0U : handle->failed_updates;
}

SSD1306_Status SSD1306_ClearError(SSD1306_Handle *handle)
{
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (handle->transfer_state != SSD1306_TRANSFER_ERROR) return SSD1306_OK;
    if (HAL_I2C_GetState(handle->config.i2c) != HAL_I2C_STATE_READY)
        return SSD1306_ERROR_BUSY;
    handle->transfer_state = SSD1306_TRANSFER_IDLE;
    handle->last_error = SSD1306_OK;
    handle->hal_error_code = HAL_I2C_ERROR_NONE;
    handle->refresh_pending = false;
    return SSD1306_OK;
}

void SSD1306_SetCallbacks(SSD1306_Handle *handle,
                          SSD1306_TransferCallback complete_callback,
                          SSD1306_TransferCallback error_callback,
                          void *user_context)
{
    if (handle == NULL) return;
    handle->complete_callback = complete_callback;
    handle->error_callback = error_callback;
    handle->callback_context = user_context;
}

void SSD1306_SetBusRecoveryCallback(SSD1306_Handle *handle,
                                     SSD1306_BusRecoveryCallback callback)
{
    if (handle == NULL) return;
    handle->recovery_callback = callback;
}

void SSD1306_I2C_MasterTxCpltCallback(SSD1306_Handle *handle,
                                      I2C_HandleTypeDef *i2c)
{
    if (handle == NULL || !handle->initialized || i2c != handle->config.i2c)
        return;
    if (handle->transfer_state == SSD1306_TRANSFER_PAGE_COMMAND) {
        (void)SSD1306_StartPageDataDma(handle);
        return;
    }
    if (handle->transfer_state == SSD1306_TRANSFER_PAGE_DATA) {
        uint8_t next_page = (uint8_t)(handle->transfer_page + 1U);
        memcpy(&handle->displayed_frame[(uint32_t)handle->transfer_page * SSD1306_WIDTH],
               &handle->transfer_frame[(uint32_t)handle->transfer_page * SSD1306_WIDTH],
               SSD1306_WIDTH);
        handle->dirty_pages &= (uint8_t)~(1U << handle->transfer_page);
        handle->transfer_page = next_page;
        if (SSD1306_FindNextDirtyPage(handle, &next_page)) {
            handle->transfer_page = next_page;
            (void)SSD1306_StartPageCommandDma(handle);
        } else {
            bool start_pending = handle->refresh_pending;
            handle->refresh_pending = false;
            handle->transfer_state = SSD1306_TRANSFER_IDLE;
            handle->update_complete = true;
            handle->last_error = SSD1306_OK;
            handle->hal_error_code = HAL_I2C_ERROR_NONE;
            handle->recovery_attempts = 0U;
            ++handle->completed_updates;
            if (handle->complete_callback != NULL)
                handle->complete_callback(handle, SSD1306_OK,
                                          handle->callback_context);
            if (start_pending && handle->transfer_state == SSD1306_TRANSFER_IDLE)
                (void)SSD1306_BeginUpdate(handle);
        }
    }
}

void SSD1306_I2C_ErrorCallback(SSD1306_Handle *handle,
                               I2C_HandleTypeDef *i2c)
{
    if (handle == NULL || !handle->initialized || i2c != handle->config.i2c ||
        !SSD1306_TransferActive(handle)) return;
    SSD1306_ReportError(handle, SSD1306_ERROR_HAL);
}

SSD1306_Status SSD1306_RecoverBus(SSD1306_Handle *handle)
{
    HAL_StatusTypeDef dma_status = HAL_OK;
    HAL_StatusTypeDef deinit_status;
    HAL_StatusTypeDef init_status;

    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (handle->recovery_callback != NULL) {
        if (!handle->recovery_callback(handle, handle->callback_context))
            return SSD1306_ERROR_HAL;
    } else {
        if (handle->config.i2c->hdmatx != NULL &&
            HAL_DMA_GetState(handle->config.i2c->hdmatx) == HAL_DMA_STATE_BUSY) {
            dma_status = HAL_DMA_Abort(handle->config.i2c->hdmatx);
            if (dma_status == HAL_ERROR &&
                HAL_DMA_GetState(handle->config.i2c->hdmatx) == HAL_DMA_STATE_READY &&
                HAL_DMA_GetError(handle->config.i2c->hdmatx) == HAL_DMA_ERROR_NO_XFER) {
                dma_status = HAL_OK;
            }
        }
        deinit_status = HAL_I2C_DeInit(handle->config.i2c);
        init_status = HAL_I2C_Init(handle->config.i2c);
        if (dma_status != HAL_OK || deinit_status != HAL_OK ||
            init_status != HAL_OK)
            return SSD1306_ERROR_HAL;
    }
    handle->transfer_state = SSD1306_TRANSFER_IDLE;
    handle->last_error = SSD1306_OK;
    handle->hal_error_code = HAL_I2C_ERROR_NONE;
    handle->refresh_pending = true;
    return SSD1306_OK;
}

SSD1306_Status SSD1306_Process(SSD1306_Handle *handle, uint32_t now_ms)
{
    uint32_t timeout_ms;

    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    timeout_ms = handle->config.dma_timeout_ms;
    if (timeout_ms == 0U) timeout_ms = 100U;

    if (SSD1306_TransferActive(handle) &&
        (uint32_t)(now_ms - handle->transfer_started_ms) >= timeout_ms) {
        SSD1306_ReportError(handle, SSD1306_ERROR_HAL);
    }
    if (handle->transfer_state != SSD1306_TRANSFER_ERROR)
        return SSD1306_OK;
    if (handle->recovery_attempts >= handle->config.max_recovery_attempts)
        return SSD1306_ERROR_HAL;

    ++handle->recovery_attempts;
    if (SSD1306_RecoverBus(handle) != SSD1306_OK)
        return SSD1306_ERROR_HAL;
    if (handle->refresh_pending) {
        handle->refresh_pending = false;
        return SSD1306_BeginUpdate(handle);
    }
    return SSD1306_OK;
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
    memset(handle->buffer, value, SSD1306_BUFFER_SIZE);
}

uint8_t *SSD1306_GetFrameBuffer(SSD1306_Handle *handle)
{
    return handle == NULL ? NULL : handle->buffer;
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

static int16_t SSD1306_Abs16(int16_t value)
{
    return value < 0 ? (int16_t)-value : value;
}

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
        if (twice >= dy) {
            error = (int16_t)(error + dy);
            x0 = (int16_t)(x0 + sx);
        }
        if (twice <= dx) {
            error = (int16_t)(error + dx);
            y0 = (int16_t)(y0 + sy);
        }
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

void SSD1306_DrawCircle(SSD1306_Handle *handle, int16_t center_x,
                        int16_t center_y, uint16_t radius,
                        SSD1306_Color color)
{
    int16_t x, y, error;
    if (radius > 255U) return;
    x = (int16_t)radius;
    y = 0;
    error = (int16_t)(1 - x);
    while (x >= y) {
        SSD1306_DrawPixel(handle, (int16_t)(center_x + x), (int16_t)(center_y + y), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x + y), (int16_t)(center_y + x), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x - y), (int16_t)(center_y + x), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x - x), (int16_t)(center_y + y), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x - x), (int16_t)(center_y - y), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x - y), (int16_t)(center_y - x), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x + y), (int16_t)(center_y - x), color);
        SSD1306_DrawPixel(handle, (int16_t)(center_x + x), (int16_t)(center_y - y), color);
        ++y;
        if (error < 0) error = (int16_t)(error + 2 * y + 1);
        else {
            --x;
            error = (int16_t)(error + 2 * (y - x) + 1);
        }
    }
}

void SSD1306_FillCircle(SSD1306_Handle *handle, int16_t center_x,
                        int16_t center_y, uint16_t radius,
                        SSD1306_Color color)
{
    int16_t x, y, error;
    if (radius > 255U) return;
    x = (int16_t)radius;
    y = 0;
    error = (int16_t)(1 - x);
    while (x >= y) {
        SSD1306_DrawLine(handle, (int16_t)(center_x - x), (int16_t)(center_y + y),
                         (int16_t)(center_x + x), (int16_t)(center_y + y), color);
        SSD1306_DrawLine(handle, (int16_t)(center_x - x), (int16_t)(center_y - y),
                         (int16_t)(center_x + x), (int16_t)(center_y - y), color);
        SSD1306_DrawLine(handle, (int16_t)(center_x - y), (int16_t)(center_y + x),
                         (int16_t)(center_x + y), (int16_t)(center_y + x), color);
        SSD1306_DrawLine(handle, (int16_t)(center_x - y), (int16_t)(center_y - x),
                         (int16_t)(center_x + y), (int16_t)(center_y - x), color);
        ++y;
        if (error < 0) error = (int16_t)(error + 2 * y + 1);
        else {
            --x;
            error = (int16_t)(error + 2 * (y - x) + 1);
        }
    }
}

void SSD1306_DrawBitmap(SSD1306_Handle *handle, int16_t x, int16_t y,
                        const uint8_t *bitmap, uint16_t width,
                        uint16_t height, SSD1306_Color color)
{
    uint32_t row, column;
    uint32_t bytes_per_row;
    if (handle == NULL || bitmap == NULL || width == 0U || height == 0U) return;
    bytes_per_row = ((uint32_t)width + 7U) / 8U;
    for (row = 0U; row < height; ++row)
        for (column = 0U; column < width; ++column)
            if ((bitmap[row * bytes_per_row + column / 8U] &
                 (uint8_t)(0x80U >> (column & 7U))) != 0U)
                SSD1306_DrawPixel(handle, (int16_t)(x + (int16_t)column),
                                  (int16_t)(y + (int16_t)row), color);
}

void SSD1306_DrawProgressBar(SSD1306_Handle *handle, int16_t x, int16_t y,
                             uint16_t width, uint16_t height,
                             uint8_t percent)
{
    uint16_t inner_width;
    if (width < 3U || height < 3U) return;
    if (percent > 100U) percent = 100U;
    SSD1306_DrawRectangle(handle, x, y, width, height, SSD1306_COLOR_WHITE);
    SSD1306_FillRectangle(handle, (int16_t)(x + 1), (int16_t)(y + 1),
                          (uint16_t)(width - 2U), (uint16_t)(height - 2U),
                          SSD1306_COLOR_BLACK);
    inner_width = (uint16_t)(((uint32_t)(width - 2U) * percent) / 100U);
    SSD1306_FillRectangle(handle, (int16_t)(x + 1), (int16_t)(y + 1),
                          inner_width, (uint16_t)(height - 2U),
                          SSD1306_COLOR_WHITE);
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
    uint32_t column, row, scale_x, scale_y;
    SSD1306_Color background;
    if (handle == NULL) return SSD1306_ERROR_NULL;
    if (!handle->initialized) return SSD1306_ERROR_STATE;
    if (scale == 0U || scale > 4U || color == SSD1306_COLOR_INVERT ||
        (uint16_t)handle->cursor_x + 6U * scale > SSD1306_WIDTH ||
        (uint16_t)handle->cursor_y + 8U * scale > SSD1306_HEIGHT)
        return SSD1306_ERROR_PARAM;
    glyph = SSD1306_GetGlyph(character);
    background = color == SSD1306_COLOR_BLACK
                     ? SSD1306_COLOR_WHITE : SSD1306_COLOR_BLACK;
    for (column = 0U; column < 6U; ++column) {
        uint8_t bits = column < 5U ? glyph[column] : 0U;
        for (row = 0U; row < 8U; ++row) {
            SSD1306_Color pixel = (bits & (1U << row)) != 0U
                                      ? color : background;
            for (scale_x = 0U; scale_x < scale; ++scale_x)
                for (scale_y = 0U; scale_y < scale; ++scale_y)
                    SSD1306_DrawPixel(
                        handle,
                        (int16_t)(handle->cursor_x + column * scale + scale_x),
                        (int16_t)(handle->cursor_y + row * scale + scale_y),
                        pixel);
        }
    }
    handle->cursor_x = (uint8_t)(handle->cursor_x + 6U * scale);
    return SSD1306_OK;
}

SSD1306_Status SSD1306_WriteString(SSD1306_Handle *handle, const char *text,
                                   uint8_t scale, SSD1306_Color color)
{
    if (handle == NULL || text == NULL) return SSD1306_ERROR_NULL;
    if (scale == 0U || scale > 4U) return SSD1306_ERROR_PARAM;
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

SSD1306_Status SSD1306_DrawText(SSD1306_Handle *handle, uint8_t x, uint8_t y,
                                const char *text, uint8_t scale,
                                SSD1306_Color color)
{
    if (handle == NULL || text == NULL) return SSD1306_ERROR_NULL;
    SSD1306_SetCursor(handle, x, y);
    return SSD1306_WriteString(handle, text, scale, color);
}
