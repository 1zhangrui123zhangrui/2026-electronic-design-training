#include "command_input.h"

static bool Command_KeyPressed(KeyScan_Handle *keys, uint8_t key)
{
    return key != COMMAND_KEY_UNUSED &&
           (KeyScan_GetEvents(keys, key) & KEY_EVENT_PRESSED) != 0U;
}

bool CommandInput_Init(CommandInput_Handle *h, const CommandInput_Config *c)
{
    if (h == NULL || c == NULL || c->keys == NULL || c->wireless == NULL ||
        !c->keys->initialized || !c->wireless->initialized ||
        c->initial_speed_level < 1U || c->initial_speed_level > 5U) return false;
    h->config = *c;
    h->speed_level = c->initial_speed_level;
    h->initialized = true;
    return true;
}

void CommandInput_SetLevel(CommandInput_Handle *h, uint8_t level)
{
    if (h != NULL && h->initialized && level >= 1U && level <= 5U) h->speed_level = level;
}

bool CommandInput_Poll(CommandInput_Handle *h, uint32_t now_ms,
                       Bluetooth_Command *command, bool *from_wireless)
{
    char line[40];
    if (h == NULL || command == NULL || from_wireless == NULL || !h->initialized) return false;
    command->type = BT_COMMAND_NONE;
    command->speed_level = 0U;
    *from_wireless = false;
    KeyScan_Update(h->config.keys, now_ms);

    if (Command_KeyPressed(h->config.keys, h->config.key_stop)) command->type = BT_COMMAND_STOP;
    else if (Command_KeyPressed(h->config.keys, h->config.key_speed_up)) {
        if (h->speed_level < 5U) ++h->speed_level;
        command->type = BT_COMMAND_SET_LEVEL;
        command->speed_level = h->speed_level;
    } else if (Command_KeyPressed(h->config.keys, h->config.key_speed_down)) {
        if (h->speed_level > 1U) --h->speed_level;
        command->type = BT_COMMAND_SET_LEVEL;
        command->speed_level = h->speed_level;
    } else if (Command_KeyPressed(h->config.keys, h->config.key_forward)) command->type = BT_COMMAND_FORWARD;
    else if (Command_KeyPressed(h->config.keys, h->config.key_reverse)) command->type = BT_COMMAND_REVERSE;

    if (command->type != BT_COMMAND_NONE) return true;
    if (HC05_ReadLine(h->config.wireless, line, sizeof(line)) == 0U) return false;
    if (!BluetoothProtocol_Parse(line, command)) return false;
    if (command->type == BT_COMMAND_SET_LEVEL) h->speed_level = command->speed_level;
    *from_wireless = true;
    return true;
}
