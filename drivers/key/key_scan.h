#ifndef KEY_SCAN_H
#define KEY_SCAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define KEY_SCAN_MAX_KEYS 8U

typedef enum {
    KEY_EVENT_NONE = 0U,
    KEY_EVENT_PRESSED = 1U << 0,
    KEY_EVENT_RELEASED = 1U << 1,
    KEY_EVENT_LONG_PRESS = 1U << 2
} Key_Event;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    bool active_low;
} Key_Config;

typedef struct {
    Key_Config config[KEY_SCAN_MAX_KEYS];
    uint8_t count;
    uint32_t debounce_ms;
    uint32_t long_press_ms;
    bool raw_state[KEY_SCAN_MAX_KEYS];
    bool stable_state[KEY_SCAN_MAX_KEYS];
    bool long_sent[KEY_SCAN_MAX_KEYS];
    uint32_t changed_at[KEY_SCAN_MAX_KEYS];
    uint32_t pressed_at[KEY_SCAN_MAX_KEYS];
    volatile uint8_t events[KEY_SCAN_MAX_KEYS];
    bool initialized;
} KeyScan_Handle;

bool KeyScan_Init(KeyScan_Handle *handle, const Key_Config *keys, uint8_t count,
                  uint32_t debounce_ms, uint32_t long_press_ms, uint32_t now_ms);
void KeyScan_Update(KeyScan_Handle *handle, uint32_t now_ms);
bool KeyScan_IsPressed(const KeyScan_Handle *handle, uint8_t key);
uint8_t KeyScan_GetEvents(KeyScan_Handle *handle, uint8_t key);
void KeyScan_ClearEvents(KeyScan_Handle *handle, uint8_t key);

#ifdef __cplusplus
}
#endif
#endif
