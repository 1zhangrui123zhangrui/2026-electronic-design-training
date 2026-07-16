#include "hc05.h"

#include <stdio.h>
#include <string.h>

#define HC05_FRAME_HEADER_1 0xAAU
#define HC05_FRAME_HEADER_2 0x55U

enum {
    FRAME_WAIT_HEADER_1 = 0,
    FRAME_WAIT_HEADER_2,
    FRAME_READ_TYPE,
    FRAME_READ_LENGTH,
    FRAME_READ_PAYLOAD,
    FRAME_READ_CRC_LOW,
    FRAME_READ_CRC_HIGH
};

static uint16_t HC05_Next(uint16_t index)
{
    return (uint16_t)((index + 1U) % HC05_RX_BUFFER_SIZE);
}

static bool HC05_ValidPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (port == NULL && pin == 0U) || (port != NULL && pin != 0U);
}

static HC05_Status HC05_ArmReceive(HC05_Handle *handle)
{
    HAL_StatusTypeDef status;
    handle->rx_armed = false;
    status = HAL_UART_Receive_IT(handle->uart, &handle->rx_byte, 1U);
    if (status != HAL_OK) return HC05_ERROR_HAL;
    handle->rx_armed = true;
    return HC05_OK;
}

static HC05_ConnectionState HC05_ReadConnection(const HC05_Handle *handle)
{
    bool high;
    if (handle->config.state_port == NULL) return HC05_CONNECTION_UNKNOWN;
    high = HAL_GPIO_ReadPin(handle->config.state_port,
                           handle->config.state_pin) == GPIO_PIN_SET;
    if (!handle->config.state_active_high) high = !high;
    return high ? HC05_CONNECTED : HC05_DISCONNECTED;
}

HC05_Status HC05_Init(HC05_Handle *handle, UART_HandleTypeDef *uart)
{
    HC05_Config config;
    if (uart == NULL) return HC05_ERROR_NULL;
    memset(&config, 0, sizeof(config));
    config.uart = uart;
    config.tx_timeout_ms = 100U;
    config.rx_retry_ms = 10U;
    return HC05_InitWithConfig(handle, &config);
}

HC05_Status HC05_InitWithConfig(HC05_Handle *handle, const HC05_Config *config)
{
    if (handle == NULL || config == NULL) return HC05_ERROR_NULL;
    if (config->uart == NULL || config->uart->Instance == NULL ||
        !HC05_ValidPin(config->key_port, config->key_pin) ||
        !HC05_ValidPin(config->state_port, config->state_pin))
        return HC05_ERROR_PARAM;

    memset(handle, 0, sizeof(*handle));
    handle->config = *config;
    handle->uart = config->uart;
    if (handle->config.tx_timeout_ms == 0U) handle->config.tx_timeout_ms = 100U;
    if (handle->config.rx_retry_ms == 0U) handle->config.rx_retry_ms = 10U;
    handle->mode = HC05_MODE_DATA;
    handle->connection_state = HC05_ReadConnection(handle);
    handle->frame_state = FRAME_WAIT_HEADER_1;
    handle->initialized = true;
    if (handle->config.key_port != NULL) {
        bool inactive = !handle->config.key_active_high;
        HAL_GPIO_WritePin(handle->config.key_port, handle->config.key_pin,
                          inactive ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    if (HC05_ArmReceive(handle) != HC05_OK) {
        handle->initialized = false;
        return HC05_ERROR_HAL;
    }
    return HC05_OK;
}

HC05_Status HC05_DeInit(HC05_Handle *handle)
{
    if (handle == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized) return HC05_ERROR_STATE;
    (void)HAL_UART_AbortReceive_IT(handle->uart);
    if (handle->tx_busy) (void)HAL_UART_AbortTransmit(handle->uart);
    handle->initialized = false;
    handle->tx_busy = false;
    handle->rx_armed = false;
    return HC05_OK;
}

HC05_Status HC05_Process(HC05_Handle *handle, uint32_t now_ms)
{
    HC05_ConnectionState state;
    if (handle == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized) return HC05_ERROR_STATE;

    if (!handle->rx_armed &&
        (uint32_t)(now_ms - handle->last_rx_retry_ms) >=
            handle->config.rx_retry_ms) {
        handle->last_rx_retry_ms = now_ms;
        (void)HC05_ArmReceive(handle);
    }
    if (handle->tx_busy &&
        (uint32_t)(now_ms - handle->tx_started_ms) >=
            handle->config.tx_timeout_ms) {
        (void)HAL_UART_AbortTransmit(handle->uart);
        handle->tx_busy = false;
        ++handle->statistics.tx_timeouts;
        if (handle->tx_callback != NULL)
            handle->tx_callback(handle, HC05_ERROR_TIMEOUT,
                                handle->callback_context);
    }

    state = HC05_ReadConnection(handle);
    if (state != HC05_CONNECTION_UNKNOWN && state != handle->connection_state) {
        handle->connection_state = state;
        ++handle->statistics.connection_changes;
        if (handle->connection_callback != NULL)
            handle->connection_callback(handle, state == HC05_CONNECTED,
                                        handle->callback_context);
    }
    return HC05_OK;
}

void HC05_RxCpltCallback(HC05_Handle *handle, UART_HandleTypeDef *uart)
{
    uint16_t next;
    if (handle == NULL || !handle->initialized || uart != handle->uart) return;
    handle->rx_armed = false;
    next = HC05_Next(handle->head);
    if (next == handle->tail) {
        ++handle->overflow_count;
        ++handle->statistics.rx_overflows;
    } else {
        handle->buffer[handle->head] = handle->rx_byte;
        handle->head = next;
        ++handle->statistics.rx_bytes;
    }
    (void)HC05_ArmReceive(handle);
}

void HC05_TxCpltCallback(HC05_Handle *handle, UART_HandleTypeDef *uart)
{
    uint16_t length;
    if (handle == NULL || !handle->initialized || uart != handle->uart ||
        !handle->tx_busy) return;
    length = handle->tx_length;
    handle->tx_busy = false;
    handle->tx_length = 0U;
    handle->statistics.tx_bytes += length;
    if (handle->tx_callback != NULL)
        handle->tx_callback(handle, HC05_OK, handle->callback_context);
}

void HC05_ErrorCallback(HC05_Handle *handle, UART_HandleTypeDef *uart)
{
    bool was_transmitting;
    if (handle == NULL || !handle->initialized || uart != handle->uart) return;
    was_transmitting = handle->tx_busy;
    handle->last_hal_error = HAL_UART_GetError(handle->uart);
    ++handle->statistics.uart_errors;
    handle->tx_busy = false;
    handle->tx_length = 0U;
    handle->rx_armed = false;
    (void)HAL_UART_AbortReceive_IT(handle->uart);
    (void)HC05_ArmReceive(handle);
    if (was_transmitting && handle->tx_callback != NULL)
        handle->tx_callback(handle, HC05_ERROR_HAL,
                            handle->callback_context);
}

void HC05_SetCallbacks(HC05_Handle *handle,
                       HC05_TransferCallback tx_callback,
                       HC05_ConnectionCallback connection_callback,
                       void *user_context)
{
    if (handle == NULL) return;
    handle->tx_callback = tx_callback;
    handle->connection_callback = connection_callback;
    handle->callback_context = user_context;
}

size_t HC05_Available(const HC05_Handle *handle)
{
    uint16_t head, tail;
    if (handle == NULL || !handle->initialized) return 0U;
    head = handle->head;
    tail = handle->tail;
    return head >= tail ? (size_t)(head - tail)
                        : (size_t)(HC05_RX_BUFFER_SIZE - tail + head);
}

int32_t HC05_PeekByte(const HC05_Handle *handle)
{
    if (handle == NULL || !handle->initialized ||
        handle->tail == handle->head) return -1;
    return handle->buffer[handle->tail];
}

int32_t HC05_ReadByte(HC05_Handle *handle)
{
    uint8_t value;
    if (handle == NULL || !handle->initialized ||
        handle->tail == handle->head) return -1;
    value = handle->buffer[handle->tail];
    handle->tail = HC05_Next(handle->tail);
    return value;
}

size_t HC05_Read(HC05_Handle *handle, uint8_t *data, size_t capacity)
{
    size_t count = 0U;
    if (handle == NULL || data == NULL) return 0U;
    while (count < capacity) {
        int32_t value = HC05_ReadByte(handle);
        if (value < 0) break;
        data[count++] = (uint8_t)value;
    }
    return count;
}

size_t HC05_ReadUntil(HC05_Handle *handle, uint8_t delimiter,
                      uint8_t *data, size_t capacity)
{
    size_t available, index;
    bool found = false;
    if (handle == NULL || data == NULL || capacity == 0U) return 0U;
    available = HC05_Available(handle);
    for (index = 0U; index < available; ++index) {
        uint16_t position = (uint16_t)((handle->tail + index) %
                                       HC05_RX_BUFFER_SIZE);
        if (handle->buffer[position] == delimiter) { found = true; break; }
    }
    if (!found) return 0U;
    index = 0U;
    while (index < capacity) {
        int32_t value = HC05_ReadByte(handle);
        if (value < 0 || (uint8_t)value == delimiter) break;
        data[index++] = (uint8_t)value;
    }
    if (index == capacity) {
        int32_t value;
        do { value = HC05_ReadByte(handle); }
        while (value >= 0 && (uint8_t)value != delimiter);
    }
    return index;
}

size_t HC05_ReadLine(HC05_Handle *handle, char *line, size_t capacity)
{
    size_t length;
    if (line == NULL || capacity < 2U) return 0U;
    length = HC05_ReadUntil(handle, '\n', (uint8_t *)line, capacity - 1U);
    while (length > 0U && line[length - 1U] == '\r') --length;
    line[length] = '\0';
    return length;
}

void HC05_FlushRx(HC05_Handle *handle)
{
    if (handle != NULL) handle->tail = handle->head;
}

HC05_Status HC05_Send(HC05_Handle *handle, const uint8_t *data,
                      uint16_t length, uint32_t timeout_ms)
{
    if (handle == NULL || data == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized || length == 0U) return HC05_ERROR_PARAM;
    if (handle->tx_busy) return HC05_ERROR_BUSY;
    if (HAL_UART_Transmit(handle->uart, (uint8_t *)data,
                          length, timeout_ms) != HAL_OK)
        return HC05_ERROR_HAL;
    handle->statistics.tx_bytes += length;
    return HC05_OK;
}

HC05_Status HC05_SendString(HC05_Handle *handle, const char *text,
                            uint32_t timeout_ms)
{
    size_t length;
    if (text == NULL) return HC05_ERROR_NULL;
    length = strlen(text);
    if (length == 0U || length > UINT16_MAX) return HC05_ERROR_PARAM;
    return HC05_Send(handle, (const uint8_t *)text,
                     (uint16_t)length, timeout_ms);
}

HC05_Status HC05_SendAsync(HC05_Handle *handle, const uint8_t *data,
                           uint16_t length)
{
    HAL_StatusTypeDef status;
    if (handle == NULL || data == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized || length == 0U ||
        length > HC05_TX_BUFFER_SIZE) return HC05_ERROR_PARAM;
    if (handle->tx_busy) return HC05_ERROR_BUSY;
    memcpy(handle->tx_buffer, data, length);
    handle->tx_length = length;
    handle->tx_busy = true;
    handle->tx_started_ms = HAL_GetTick();
    status = handle->config.use_tx_dma
                 ? HAL_UART_Transmit_DMA(handle->uart, handle->tx_buffer, length)
                 : HAL_UART_Transmit_IT(handle->uart, handle->tx_buffer, length);
    if (status != HAL_OK) {
        handle->tx_busy = false;
        handle->tx_length = 0U;
        return status == HAL_BUSY ? HC05_ERROR_BUSY : HC05_ERROR_HAL;
    }
    return HC05_OK;
}

HC05_Status HC05_SendStringAsync(HC05_Handle *handle, const char *text)
{
    size_t length;
    if (text == NULL) return HC05_ERROR_NULL;
    length = strlen(text);
    if (length == 0U || length > UINT16_MAX) return HC05_ERROR_PARAM;
    return HC05_SendAsync(handle, (const uint8_t *)text, (uint16_t)length);
}

bool HC05_IsTxBusy(const HC05_Handle *handle)
{
    return handle != NULL && handle->tx_busy;
}

HC05_Status HC05_SetMode(HC05_Handle *handle, HC05_Mode mode)
{
    bool level;
    if (handle == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized ||
        (mode != HC05_MODE_DATA && mode != HC05_MODE_AT))
        return HC05_ERROR_PARAM;
    if (handle->config.key_port != NULL) {
        level = mode == HC05_MODE_AT
                    ? handle->config.key_active_high
                    : !handle->config.key_active_high;
        HAL_GPIO_WritePin(handle->config.key_port, handle->config.key_pin,
                          level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    handle->mode = mode;
    return HC05_OK;
}

HC05_Mode HC05_GetMode(const HC05_Handle *handle)
{
    return handle == NULL ? HC05_MODE_DATA : handle->mode;
}

HC05_ConnectionState HC05_GetConnectionState(const HC05_Handle *handle)
{
    return handle == NULL ? HC05_CONNECTION_UNKNOWN : handle->connection_state;
}

bool HC05_IsConnected(const HC05_Handle *handle)
{
    return HC05_GetConnectionState(handle) == HC05_CONNECTED;
}

static bool HC05_ValidATText(const char *text, size_t max_length)
{
    size_t length;
    if (text == NULL) return false;
    length = strlen(text);
    return length > 0U && length <= max_length &&
           strchr(text, '\r') == NULL && strchr(text, '\n') == NULL;
}

HC05_Status HC05_ATCommand(HC05_Handle *handle, const char *command,
                           char *response, size_t response_capacity,
                           uint32_t timeout_ms)
{
    char command_line[96];
    char line[HC05_AT_RESPONSE_SIZE];
    uint32_t started;
    int written;
    if (handle == NULL || command == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized || handle->mode != HC05_MODE_AT ||
        !HC05_ValidATText(command, 90U) || timeout_ms == 0U)
        return HC05_ERROR_PARAM;
    if (response != NULL && response_capacity > 0U) response[0] = '\0';
    HC05_FlushRx(handle);
    written = snprintf(command_line, sizeof(command_line), "%s\r\n", command);
    if (written <= 0 || (size_t)written >= sizeof(command_line))
        return HC05_ERROR_BUFFER;
    {
        HC05_Status send_status = HC05_Send(
            handle, (const uint8_t *)command_line,
            (uint16_t)written, timeout_ms);
        if (send_status != HC05_OK) return send_status;
    }

    started = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - started) < timeout_ms) {
        size_t length = HC05_ReadLine(handle, line, sizeof(line));
        if (length == 0U) {
            HAL_Delay(1U);
            continue;
        }
        if (strncmp(line, "ERROR", 5U) == 0 ||
            strncmp(line, "FAIL", 4U) == 0) {
            if (response != NULL && response_capacity > 0U) {
                strncpy(response, line, response_capacity - 1U);
                response[response_capacity - 1U] = '\0';
            }
            return HC05_ERROR_RESPONSE;
        }
        if (strncmp(line, "OK", 2U) == 0) return HC05_OK;
        if (response != NULL && response_capacity > 0U && response[0] == '\0') {
            strncpy(response, line, response_capacity - 1U);
            response[response_capacity - 1U] = '\0';
        }
    }
    return HC05_ERROR_TIMEOUT;
}

HC05_Status HC05_ATSetName(HC05_Handle *handle, const char *name,
                           uint32_t timeout_ms)
{
    char command[48];
    if (!HC05_ValidATText(name, 32U)) return HC05_ERROR_PARAM;
    (void)snprintf(command, sizeof(command), "AT+NAME=%s", name);
    return HC05_ATCommand(handle, command, NULL, 0U, timeout_ms);
}

HC05_Status HC05_ATSetPassword(HC05_Handle *handle, const char *password,
                               uint32_t timeout_ms)
{
    char command[32];
    if (!HC05_ValidATText(password, 16U)) return HC05_ERROR_PARAM;
    (void)snprintf(command, sizeof(command), "AT+PSWD=%s", password);
    return HC05_ATCommand(handle, command, NULL, 0U, timeout_ms);
}

HC05_Status HC05_ATSetRole(HC05_Handle *handle, HC05_Role role,
                           uint32_t timeout_ms)
{
    char command[20];
    if (role > HC05_ROLE_SLAVE_LOOP) return HC05_ERROR_PARAM;
    (void)snprintf(command, sizeof(command), "AT+ROLE=%u", (unsigned)role);
    return HC05_ATCommand(handle, command, NULL, 0U, timeout_ms);
}

HC05_Status HC05_ATSetUart(HC05_Handle *handle, uint32_t baud_rate,
                           uint8_t stop_bits, uint8_t parity,
                           uint32_t timeout_ms)
{
    char command[40];
    if (baud_rate == 0U || stop_bits > 1U || parity > 2U)
        return HC05_ERROR_PARAM;
    (void)snprintf(command, sizeof(command), "AT+UART=%lu,%u,%u",
                   (unsigned long)baud_rate, (unsigned)stop_bits,
                   (unsigned)parity);
    return HC05_ATCommand(handle, command, NULL, 0U, timeout_ms);
}

HC05_Status HC05_ATReset(HC05_Handle *handle, uint32_t timeout_ms)
{
    return HC05_ATCommand(handle, "AT+RESET", NULL, 0U, timeout_ms);
}

static uint16_t HC05_CRC16Update(uint16_t crc, uint8_t byte)
{
    uint8_t bit;
    crc ^= (uint16_t)byte << 8U;
    for (bit = 0U; bit < 8U; ++bit)
        crc = (crc & 0x8000U) != 0U
                  ? (uint16_t)((crc << 1U) ^ 0x1021U)
                  : (uint16_t)(crc << 1U);
    return crc;
}

uint16_t HC05_CRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    size_t index;
    if (data == NULL && length > 0U) return 0U;
    for (index = 0U; index < length; ++index)
        crc = HC05_CRC16Update(crc, data[index]);
    return crc;
}

static uint16_t HC05_BuildFrame(uint8_t *buffer, uint8_t type,
                                const uint8_t *payload, uint8_t length)
{
    uint16_t crc;
    buffer[0] = HC05_FRAME_HEADER_1;
    buffer[1] = HC05_FRAME_HEADER_2;
    buffer[2] = type;
    buffer[3] = length;
    if (length > 0U) memcpy(&buffer[4], payload, length);
    crc = HC05_CRC16(&buffer[2], (size_t)length + 2U);
    buffer[4U + length] = (uint8_t)(crc & 0xFFU);
    buffer[5U + length] = (uint8_t)(crc >> 8U);
    return (uint16_t)(length + 6U);
}

HC05_Status HC05_SendFrame(HC05_Handle *handle, uint8_t type,
                           const uint8_t *payload, uint8_t length,
                           uint32_t timeout_ms)
{
    uint8_t frame[HC05_FRAME_MAX_PAYLOAD + 6U];
    uint16_t frame_length;
    if (length > HC05_FRAME_MAX_PAYLOAD ||
        (length > 0U && payload == NULL)) return HC05_ERROR_PARAM;
    frame_length = HC05_BuildFrame(frame, type, payload, length);
    return HC05_Send(handle, frame, frame_length, timeout_ms);
}

HC05_Status HC05_SendFrameAsync(HC05_Handle *handle, uint8_t type,
                                const uint8_t *payload, uint8_t length)
{
    uint8_t frame[HC05_FRAME_MAX_PAYLOAD + 6U];
    uint16_t frame_length;
    if (length > HC05_FRAME_MAX_PAYLOAD ||
        (length > 0U && payload == NULL)) return HC05_ERROR_PARAM;
    frame_length = HC05_BuildFrame(frame, type, payload, length);
    return HC05_SendAsync(handle, frame, frame_length);
}

HC05_Status HC05_TryReadFrame(HC05_Handle *handle, HC05_Frame *frame)
{
    int32_t value;
    if (handle == NULL || frame == NULL) return HC05_ERROR_NULL;
    if (!handle->initialized) return HC05_ERROR_STATE;
    while ((value = HC05_ReadByte(handle)) >= 0) {
        uint8_t byte = (uint8_t)value;
        switch (handle->frame_state) {
        case FRAME_WAIT_HEADER_1:
            if (byte == HC05_FRAME_HEADER_1)
                handle->frame_state = FRAME_WAIT_HEADER_2;
            break;
        case FRAME_WAIT_HEADER_2:
            if (byte == HC05_FRAME_HEADER_2)
                handle->frame_state = FRAME_READ_TYPE;
            else
                handle->frame_state = byte == HC05_FRAME_HEADER_1
                                          ? FRAME_WAIT_HEADER_2
                                          : FRAME_WAIT_HEADER_1;
            break;
        case FRAME_READ_TYPE:
            handle->frame_type = byte;
            handle->frame_crc = HC05_CRC16Update(0xFFFFU, byte);
            handle->frame_state = FRAME_READ_LENGTH;
            break;
        case FRAME_READ_LENGTH:
            if (byte > HC05_FRAME_MAX_PAYLOAD) {
                handle->frame_state = FRAME_WAIT_HEADER_1;
                return HC05_ERROR_BUFFER;
            }
            handle->frame_length = byte;
            handle->frame_index = 0U;
            handle->frame_crc = HC05_CRC16Update(handle->frame_crc, byte);
            handle->frame_state = byte == 0U
                                      ? FRAME_READ_CRC_LOW
                                      : FRAME_READ_PAYLOAD;
            break;
        case FRAME_READ_PAYLOAD:
            handle->frame_payload[handle->frame_index++] = byte;
            handle->frame_crc = HC05_CRC16Update(handle->frame_crc, byte);
            if (handle->frame_index >= handle->frame_length)
                handle->frame_state = FRAME_READ_CRC_LOW;
            break;
        case FRAME_READ_CRC_LOW:
            handle->frame_received_crc = byte;
            handle->frame_state = FRAME_READ_CRC_HIGH;
            break;
        case FRAME_READ_CRC_HIGH:
            handle->frame_received_crc |= (uint16_t)byte << 8U;
            handle->frame_state = FRAME_WAIT_HEADER_1;
            if (handle->frame_received_crc != handle->frame_crc) {
                ++handle->statistics.crc_errors;
                return HC05_ERROR_CRC;
            }
            frame->type = handle->frame_type;
            frame->length = handle->frame_length;
            if (frame->length > 0U)
                memcpy(frame->payload, handle->frame_payload, frame->length);
            ++handle->statistics.valid_frames;
            return HC05_OK;
        default:
            handle->frame_state = FRAME_WAIT_HEADER_1;
            break;
        }
    }
    return HC05_ERROR_BUSY;
}

const HC05_Statistics *HC05_GetStatistics(const HC05_Handle *handle)
{
    return handle == NULL ? NULL : &handle->statistics;
}

void HC05_ClearStatistics(HC05_Handle *handle)
{
    if (handle == NULL) return;
    memset(&handle->statistics, 0, sizeof(handle->statistics));
    handle->overflow_count = 0U;
}

uint32_t HC05_GetLastHalError(const HC05_Handle *handle)
{
    return handle == NULL ? 0U : handle->last_hal_error;
}
