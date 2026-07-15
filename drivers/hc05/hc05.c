#include "hc05.h"
#include <string.h>

static uint16_t HC05_Next(uint16_t index)
{
    return (uint16_t)((index + 1U) % HC05_RX_BUFFER_SIZE);
}

HC05_Status HC05_Init(HC05_Handle *h, UART_HandleTypeDef *uart)
{
    HAL_StatusTypeDef status;
    if (h == NULL || uart == NULL) return HC05_ERROR_NULL;
    if (uart->Instance == NULL) return HC05_ERROR_PARAM;
    h->uart = uart;
    h->head = h->tail = 0U;
    h->overflow_count = 0U;
    h->initialized = true;
    status = HAL_UART_Receive_IT(uart, &h->rx_byte, 1U);
    if (status != HAL_OK) {
        h->initialized = false;
        return HC05_ERROR_HAL;
    }
    return HC05_OK;
}

HC05_Status HC05_DeInit(HC05_Handle *h)
{
    if (h == NULL) return HC05_ERROR_NULL;
    if (!h->initialized) return HC05_ERROR_PARAM;
    (void)HAL_UART_AbortReceive_IT(h->uart);
    h->initialized = false;
    return HC05_OK;
}

void HC05_RxCpltCallback(HC05_Handle *h, UART_HandleTypeDef *uart)
{
    uint16_t next;
    if (h == NULL || !h->initialized || uart != h->uart) return;
    next = HC05_Next(h->head);
    if (next == h->tail) {
        h->overflow_count++;
    } else {
        h->buffer[h->head] = h->rx_byte;
        h->head = next;
    }
    (void)HAL_UART_Receive_IT(h->uart, &h->rx_byte, 1U);
}

void HC05_ErrorCallback(HC05_Handle *h, UART_HandleTypeDef *uart)
{
    if (h == NULL || !h->initialized || uart != h->uart) return;
    (void)HAL_UART_AbortReceive_IT(h->uart);
    (void)HAL_UART_Receive_IT(h->uart, &h->rx_byte, 1U);
}

size_t HC05_Available(const HC05_Handle *h)
{
    uint16_t head, tail;
    if (h == NULL || !h->initialized) return 0U;
    head = h->head;
    tail = h->tail;
    return head >= tail ? (size_t)(head - tail)
                        : (size_t)(HC05_RX_BUFFER_SIZE - tail + head);
}

int32_t HC05_ReadByte(HC05_Handle *h)
{
    uint8_t value;
    if (h == NULL || !h->initialized || h->tail == h->head) return -1;
    value = h->buffer[h->tail];
    h->tail = HC05_Next(h->tail);
    return value;
}

size_t HC05_Read(HC05_Handle *h, uint8_t *data, size_t capacity)
{
    size_t count = 0U;
    if (h == NULL || data == NULL) return 0U;
    while (count < capacity) {
        int32_t value = HC05_ReadByte(h);
        if (value < 0) break;
        data[count++] = (uint8_t)value;
    }
    return count;
}

size_t HC05_ReadLine(HC05_Handle *h, char *line, size_t capacity)
{
    size_t available, i;
    bool complete = false;
    if (h == NULL || line == NULL || capacity < 2U) return 0U;
    available = HC05_Available(h);
    for (i = 0U; i < available; ++i) {
        uint16_t index = (uint16_t)((h->tail + i) % HC05_RX_BUFFER_SIZE);
        if (h->buffer[index] == '\n') { complete = true; break; }
    }
    if (!complete) return 0U;

    i = 0U;
    while (i + 1U < capacity) {
        int32_t value = HC05_ReadByte(h);
        if (value < 0 || value == '\n') break;
        if (value != '\r') line[i++] = (char)value;
    }
    line[i] = '\0';
    if (i + 1U == capacity) {
        int32_t value;
        do { value = HC05_ReadByte(h); } while (value >= 0 && value != '\n');
    }
    return i;
}

void HC05_FlushRx(HC05_Handle *h)
{
    if (h == NULL) return;
    h->tail = h->head;
}

HC05_Status HC05_Send(HC05_Handle *h, const uint8_t *data, uint16_t length, uint32_t timeout_ms)
{
    if (h == NULL || data == NULL) return HC05_ERROR_NULL;
    if (!h->initialized || length == 0U) return HC05_ERROR_PARAM;
    return HAL_UART_Transmit(h->uart, (uint8_t *)data, length, timeout_ms) == HAL_OK
               ? HC05_OK : HC05_ERROR_HAL;
}

HC05_Status HC05_SendString(HC05_Handle *h, const char *text, uint32_t timeout_ms)
{
    size_t length;
    if (text == NULL) return HC05_ERROR_NULL;
    length = strlen(text);
    if (length == 0U || length > UINT16_MAX) return HC05_ERROR_PARAM;
    return HC05_Send(h, (const uint8_t *)text, (uint16_t)length, timeout_ms);
}
