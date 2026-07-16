#ifndef HC05_H
#define HC05_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HC05_RX_BUFFER_SIZE 256U
#define HC05_TX_BUFFER_SIZE 256U
#define HC05_FRAME_MAX_PAYLOAD 64U
#define HC05_AT_RESPONSE_SIZE 128U

typedef enum {
    HC05_OK = 0,
    HC05_ERROR_NULL,
    HC05_ERROR_PARAM,
    HC05_ERROR_STATE,
    HC05_ERROR_BUSY,
    HC05_ERROR_TIMEOUT,
    HC05_ERROR_RESPONSE,
    HC05_ERROR_HAL,
    HC05_ERROR_BUFFER,
    HC05_ERROR_CRC
} HC05_Status;

typedef enum { HC05_MODE_DATA = 0, HC05_MODE_AT } HC05_Mode;
typedef enum { HC05_ROLE_SLAVE = 0, HC05_ROLE_MASTER = 1, HC05_ROLE_SLAVE_LOOP = 2 } HC05_Role;
typedef enum { HC05_CONNECTION_UNKNOWN = 0, HC05_DISCONNECTED, HC05_CONNECTED } HC05_ConnectionState;

typedef struct {
    uint8_t type;
    uint8_t length;
    uint8_t payload[HC05_FRAME_MAX_PAYLOAD];
} HC05_Frame;

typedef struct {
    UART_HandleTypeDef *uart;
    GPIO_TypeDef *key_port;
    uint16_t key_pin;
    bool key_active_high;
    GPIO_TypeDef *state_port;
    uint16_t state_pin;
    bool state_active_high;
    bool use_tx_dma;
    uint32_t tx_timeout_ms;
    uint32_t rx_retry_ms;
} HC05_Config;

typedef struct {
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint32_t rx_overflows;
    uint32_t uart_errors;
    uint32_t tx_timeouts;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t connection_changes;
} HC05_Statistics;

typedef struct HC05_Handle HC05_Handle;
typedef void (*HC05_TransferCallback)(HC05_Handle *handle, HC05_Status status,
                                      void *user_context);
typedef void (*HC05_ConnectionCallback)(HC05_Handle *handle, bool connected,
                                        void *user_context);

struct HC05_Handle {
    HC05_Config config;
    UART_HandleTypeDef *uart;
    volatile uint16_t head;
    volatile uint16_t tail;
    uint8_t rx_byte;
    uint8_t buffer[HC05_RX_BUFFER_SIZE];
    uint8_t tx_buffer[HC05_TX_BUFFER_SIZE];
    volatile uint16_t tx_length;
    volatile bool tx_busy;
    volatile bool rx_armed;
    volatile uint32_t overflow_count;
    volatile uint32_t last_hal_error;
    uint32_t tx_started_ms;
    uint32_t last_rx_retry_ms;
    HC05_Mode mode;
    HC05_ConnectionState connection_state;
    HC05_Statistics statistics;
    HC05_TransferCallback tx_callback;
    HC05_ConnectionCallback connection_callback;
    void *callback_context;
    uint8_t frame_state;
    uint8_t frame_type;
    uint8_t frame_length;
    uint8_t frame_index;
    uint16_t frame_crc;
    uint16_t frame_received_crc;
    uint8_t frame_payload[HC05_FRAME_MAX_PAYLOAD];
    bool initialized;
};

HC05_Status HC05_Init(HC05_Handle *handle, UART_HandleTypeDef *uart);
HC05_Status HC05_InitWithConfig(HC05_Handle *handle, const HC05_Config *config);
HC05_Status HC05_DeInit(HC05_Handle *handle);
HC05_Status HC05_Process(HC05_Handle *handle, uint32_t now_ms);

void HC05_RxCpltCallback(HC05_Handle *handle, UART_HandleTypeDef *uart);
void HC05_TxCpltCallback(HC05_Handle *handle, UART_HandleTypeDef *uart);
void HC05_ErrorCallback(HC05_Handle *handle, UART_HandleTypeDef *uart);
void HC05_SetCallbacks(HC05_Handle *handle,
                       HC05_TransferCallback tx_callback,
                       HC05_ConnectionCallback connection_callback,
                       void *user_context);

size_t HC05_Available(const HC05_Handle *handle);
int32_t HC05_PeekByte(const HC05_Handle *handle);
int32_t HC05_ReadByte(HC05_Handle *handle);
size_t HC05_Read(HC05_Handle *handle, uint8_t *data, size_t capacity);
size_t HC05_ReadUntil(HC05_Handle *handle, uint8_t delimiter,
                      uint8_t *data, size_t capacity);
size_t HC05_ReadLine(HC05_Handle *handle, char *line, size_t capacity);
void HC05_FlushRx(HC05_Handle *handle);

HC05_Status HC05_Send(HC05_Handle *handle, const uint8_t *data,
                      uint16_t length, uint32_t timeout_ms);
HC05_Status HC05_SendString(HC05_Handle *handle, const char *text,
                            uint32_t timeout_ms);
HC05_Status HC05_SendAsync(HC05_Handle *handle, const uint8_t *data,
                           uint16_t length);
HC05_Status HC05_SendStringAsync(HC05_Handle *handle, const char *text);
bool HC05_IsTxBusy(const HC05_Handle *handle);

HC05_Status HC05_SetMode(HC05_Handle *handle, HC05_Mode mode);
HC05_Mode HC05_GetMode(const HC05_Handle *handle);
HC05_ConnectionState HC05_GetConnectionState(const HC05_Handle *handle);
bool HC05_IsConnected(const HC05_Handle *handle);

HC05_Status HC05_ATCommand(HC05_Handle *handle, const char *command,
                           char *response, size_t response_capacity,
                           uint32_t timeout_ms);
HC05_Status HC05_ATSetName(HC05_Handle *handle, const char *name,
                           uint32_t timeout_ms);
HC05_Status HC05_ATSetPassword(HC05_Handle *handle, const char *password,
                               uint32_t timeout_ms);
HC05_Status HC05_ATSetRole(HC05_Handle *handle, HC05_Role role,
                           uint32_t timeout_ms);
HC05_Status HC05_ATSetUart(HC05_Handle *handle, uint32_t baud_rate,
                           uint8_t stop_bits, uint8_t parity,
                           uint32_t timeout_ms);
HC05_Status HC05_ATReset(HC05_Handle *handle, uint32_t timeout_ms);

uint16_t HC05_CRC16(const uint8_t *data, size_t length);
HC05_Status HC05_SendFrame(HC05_Handle *handle, uint8_t type,
                           const uint8_t *payload, uint8_t length,
                           uint32_t timeout_ms);
HC05_Status HC05_SendFrameAsync(HC05_Handle *handle, uint8_t type,
                                const uint8_t *payload, uint8_t length);
HC05_Status HC05_TryReadFrame(HC05_Handle *handle, HC05_Frame *frame);

const HC05_Statistics *HC05_GetStatistics(const HC05_Handle *handle);
void HC05_ClearStatistics(HC05_Handle *handle);
uint32_t HC05_GetLastHalError(const HC05_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
