#ifndef COMMAND_INPUT_H
#define COMMAND_INPUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "bluetooth_protocol.h"
#include "hc05.h"
#include "key_scan.h"
#include <stdbool.h>
#include <stdint.h>

#define COMMAND_KEY_UNUSED 0xFFU

typedef struct {
    KeyScan_Handle *keys;
    HC05_Handle *wireless;
    uint8_t key_forward;
    uint8_t key_reverse;
    uint8_t key_speed_up;
    uint8_t key_speed_down;
    uint8_t key_stop;
    uint8_t initial_speed_level;
} CommandInput_Config;

typedef struct {
    CommandInput_Config config;
    uint8_t speed_level;
    bool initialized;
} CommandInput_Handle;

bool CommandInput_Init(CommandInput_Handle *handle, const CommandInput_Config *config);
bool CommandInput_Poll(CommandInput_Handle *handle, uint32_t now_ms,
                       Bluetooth_Command *command, bool *from_wireless);
void CommandInput_SetLevel(CommandInput_Handle *handle, uint8_t level_1_to_5);

#ifdef __cplusplus
}
#endif
#endif
