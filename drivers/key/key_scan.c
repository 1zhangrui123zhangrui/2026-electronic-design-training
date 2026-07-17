#include "key_scan.h"

static bool Key_Read(const Key_Config *key)
{
    bool high = HAL_GPIO_ReadPin(key->port, key->pin) == GPIO_PIN_SET;
    return key->active_low ? !high : high;
}

bool KeyScan_Init(KeyScan_Handle *h, const Key_Config *keys, uint8_t count,
                  uint32_t debounce_ms, uint32_t long_press_ms, uint32_t now_ms)
{
    uint32_t i;
    if (h == NULL || keys == NULL || count == 0U || count > KEY_SCAN_MAX_KEYS ||
        debounce_ms == 0U || (long_press_ms > 0U && long_press_ms <= debounce_ms)) return false;
    h->count = count;
    h->debounce_ms = debounce_ms;
    h->long_press_ms = long_press_ms;
    for (i = 0U; i < count; ++i) {
        bool state;
        if (keys[i].port == NULL || keys[i].pin == 0U) return false;
        h->config[i] = keys[i];
        state = Key_Read(&keys[i]);
        h->raw_state[i] = state;
        h->stable_state[i] = state;
        h->long_sent[i] = false;
        h->changed_at[i] = now_ms;
        h->pressed_at[i] = now_ms;
        h->events[i] = KEY_EVENT_NONE;
    }
    h->initialized = true;
    return true;
}

void KeyScan_Update(KeyScan_Handle *h, uint32_t now_ms)
{
    uint32_t i;
    if (h == NULL || !h->initialized) return;
    for (i = 0U; i < h->count; ++i) {
        bool raw = Key_Read(&h->config[i]);
        if (raw != h->raw_state[i]) {
            h->raw_state[i] = raw;
            h->changed_at[i] = now_ms;
        }
        if (raw != h->stable_state[i] && (uint32_t)(now_ms - h->changed_at[i]) >= h->debounce_ms) {
            h->stable_state[i] = raw;
            if (raw) {
                h->pressed_at[i] = now_ms;
                h->long_sent[i] = false;
                h->events[i] |= KEY_EVENT_PRESSED;
            } else {
                h->events[i] |= KEY_EVENT_RELEASED;
                h->long_sent[i] = false;
            }
        }
        if (h->stable_state[i] && h->long_press_ms > 0U && !h->long_sent[i] &&
            (uint32_t)(now_ms - h->pressed_at[i]) >= h->long_press_ms) {
            h->events[i] |= KEY_EVENT_LONG_PRESS;
            h->long_sent[i] = true;
        }
    }
}

bool KeyScan_IsPressed(const KeyScan_Handle *h, uint8_t key)
{
    return h != NULL && h->initialized && key < h->count && h->stable_state[key];
}

uint8_t KeyScan_GetEvents(KeyScan_Handle *h, uint8_t key)
{
    uint8_t events;
    if (h == NULL || !h->initialized || key >= h->count) return KEY_EVENT_NONE;
    events = h->events[key];
    h->events[key] = KEY_EVENT_NONE;
    return events;
}

void KeyScan_ClearEvents(KeyScan_Handle *h, uint8_t key)
{
    if (h != NULL && h->initialized && key < h->count) h->events[key] = KEY_EVENT_NONE;
}
