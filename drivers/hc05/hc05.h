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

typedef enum { HC05_OK = 0, HC05_ERROR_NULL, HC05_ERROR_PARAM, HC05_ERROR_HAL, HC05_ERROR_BUFFER } HC05_Status;

typedef struct {
    UART_HandleTypeDef *uart;
    volatile uint16_t head;
    volatile uint16_t tail;
    uint8_t rx_byte;
    uint8_t buffer[HC05_RX_BUFFER_SIZE];
    volatile uint32_t overflow_count;
    bool initialized;
} HC05_Handle;

HC05_Status HC05_Init(HC05_Handle *handle, UART_HandleTypeDef *uart);
HC05_Status HC05_DeInit(HC05_Handle *handle);
void HC05_RxCpltCallback(HC05_Handle *handle, UART_HandleTypeDef *uart);
void HC05_ErrorCallback(HC05_Handle *handle, UART_HandleTypeDef *uart);
size_t HC05_Available(const HC05_Handle *handle);
int32_t HC05_ReadByte(HC05_Handle *handle);
size_t HC05_Read(HC05_Handle *handle, uint8_t *data, size_t capacity);
size_t HC05_ReadLine(HC05_Handle *handle, char *line, size_t capacity);
void HC05_FlushRx(HC05_Handle *handle);
HC05_Status HC05_Send(HC05_Handle *handle, const uint8_t *data, uint16_t length, uint32_t timeout_ms);
HC05_Status HC05_SendString(HC05_Handle *handle, const char *text, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
#endif
