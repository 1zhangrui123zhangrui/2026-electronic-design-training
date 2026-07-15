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
#define SSD1306_PAGE_COUNT (SSD1306_HEIGHT / 8U)
#define SSD1306_BUFFER_SIZE (SSD1306_WIDTH * SSD1306_PAGE_COUNT)
#define SSD1306_DEFAULT_ADDRESS 0x3CU

typedef enum {
    SSD1306_OK = 0,
    SSD1306_ERROR_NULL,
    SSD1306_ERROR_PARAM,
    SSD1306_ERROR_STATE,
    SSD1306_ERROR_BUSY,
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

typedef enum {
    SSD1306_TRANSFER_IDLE = 0,
    SSD1306_TRANSFER_PAGE_COMMAND,
    SSD1306_TRANSFER_PAGE_DATA,
    SSD1306_TRANSFER_ERROR
} SSD1306_TransferState;

typedef struct SSD1306_Handle SSD1306_Handle;
typedef void (*SSD1306_TransferCallback)(SSD1306_Handle *handle,
                                         SSD1306_Status status,
                                         void *user_context);

typedef bool (*SSD1306_BusRecoveryCallback)(SSD1306_Handle *handle,
                                            void *user_context);

typedef struct {
    I2C_HandleTypeDef *i2c;
    uint8_t address_7bit;
    uint32_t timeout_ms;
    uint32_t dma_timeout_ms;
    uint8_t max_recovery_attempts;
    SSD1306_Rotation rotation;
} SSD1306_Config;

struct SSD1306_Handle {
    SSD1306_Config config;
    uint8_t buffer[SSD1306_BUFFER_SIZE];
    uint8_t displayed_frame[SSD1306_BUFFER_SIZE];
    uint8_t transfer_frame[SSD1306_BUFFER_SIZE];
    uint8_t dma_packet[SSD1306_WIDTH + 1U];
    uint8_t cursor_x;
    uint8_t cursor_y;
    volatile uint8_t transfer_page;
    volatile uint8_t dirty_pages;
    volatile uint8_t dirty_page_count;
    volatile uint32_t transfer_started_ms;
    volatile uint8_t recovery_attempts;
    volatile SSD1306_TransferState transfer_state;
    volatile SSD1306_Status last_error;
    volatile uint32_t hal_error_code;
    volatile uint32_t completed_updates;
    volatile uint32_t failed_updates;
    volatile bool refresh_pending;
    volatile bool update_complete;
    SSD1306_TransferCallback complete_callback;
    SSD1306_TransferCallback error_callback;
    SSD1306_BusRecoveryCallback recovery_callback;
    void *callback_context;
    bool initialized;
};

SSD1306_Status SSD1306_Init(SSD1306_Handle *handle,
                            const SSD1306_Config *config);
SSD1306_Status SSD1306_DeInit(SSD1306_Handle *handle);
bool SSD1306_IsReady(const SSD1306_Handle *handle);
SSD1306_Status SSD1306_SetDisplayOn(SSD1306_Handle *handle, bool on);
SSD1306_Status SSD1306_SetContrast(SSD1306_Handle *handle, uint8_t contrast);
SSD1306_Status SSD1306_SetHardwareInvert(SSD1306_Handle *handle, bool invert);

SSD1306_Status SSD1306_StartUpdate(SSD1306_Handle *handle);
SSD1306_Status SSD1306_RequestUpdate(SSD1306_Handle *handle);
SSD1306_Status SSD1306_Process(SSD1306_Handle *handle, uint32_t now_ms);
SSD1306_Status SSD1306_RecoverBus(SSD1306_Handle *handle);
bool SSD1306_IsBusy(const SSD1306_Handle *handle);
bool SSD1306_HasPendingUpdate(const SSD1306_Handle *handle);
bool SSD1306_TakeUpdateComplete(SSD1306_Handle *handle);
SSD1306_TransferState SSD1306_GetTransferState(const SSD1306_Handle *handle);
SSD1306_Status SSD1306_GetLastError(const SSD1306_Handle *handle);
uint32_t SSD1306_GetHalErrorCode(const SSD1306_Handle *handle);
uint32_t SSD1306_GetCompletedUpdateCount(const SSD1306_Handle *handle);
uint32_t SSD1306_GetFailedUpdateCount(const SSD1306_Handle *handle);
SSD1306_Status SSD1306_ClearError(SSD1306_Handle *handle);
void SSD1306_SetCallbacks(SSD1306_Handle *handle,
                          SSD1306_TransferCallback complete_callback,
                          SSD1306_TransferCallback error_callback,
                          void *user_context);
void SSD1306_SetBusRecoveryCallback(SSD1306_Handle *handle,
                                    SSD1306_BusRecoveryCallback callback);

void SSD1306_I2C_MasterTxCpltCallback(SSD1306_Handle *handle,
                                      I2C_HandleTypeDef *i2c);
void SSD1306_I2C_ErrorCallback(SSD1306_Handle *handle,
                               I2C_HandleTypeDef *i2c);

void SSD1306_Fill(SSD1306_Handle *handle, SSD1306_Color color);
uint8_t *SSD1306_GetFrameBuffer(SSD1306_Handle *handle);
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
void SSD1306_DrawCircle(SSD1306_Handle *handle, int16_t center_x,
                        int16_t center_y, uint16_t radius,
                        SSD1306_Color color);
void SSD1306_FillCircle(SSD1306_Handle *handle, int16_t center_x,
                        int16_t center_y, uint16_t radius,
                        SSD1306_Color color);
void SSD1306_DrawBitmap(SSD1306_Handle *handle, int16_t x, int16_t y,
                        const uint8_t *bitmap, uint16_t width,
                        uint16_t height, SSD1306_Color color);
void SSD1306_DrawProgressBar(SSD1306_Handle *handle, int16_t x, int16_t y,
                             uint16_t width, uint16_t height,
                             uint8_t percent);

void SSD1306_SetCursor(SSD1306_Handle *handle, uint8_t x, uint8_t y);
SSD1306_Status SSD1306_WriteChar(SSD1306_Handle *handle, char character,
                                 uint8_t scale, SSD1306_Color color);
SSD1306_Status SSD1306_WriteString(SSD1306_Handle *handle, const char *text,
                                   uint8_t scale, SSD1306_Color color);
SSD1306_Status SSD1306_DrawText(SSD1306_Handle *handle, uint8_t x, uint8_t y,
                                const char *text, uint8_t scale,
                                SSD1306_Color color);

#ifdef __cplusplus
}
#endif

#endif
