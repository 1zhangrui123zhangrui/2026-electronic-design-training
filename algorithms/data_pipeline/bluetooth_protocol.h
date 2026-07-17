#ifndef BLUETOOTH_PROTOCOL_H
#define BLUETOOTH_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BT_COMMAND_NONE = 0,
    BT_COMMAND_FORWARD,
    BT_COMMAND_REVERSE,
    BT_COMMAND_STOP,
    BT_COMMAND_SET_LEVEL,
    BT_COMMAND_STATUS,
    BT_COMMAND_CLEAR_FAULT,
    BT_COMMAND_PING
} Bluetooth_CommandType;

typedef struct {
    Bluetooth_CommandType type;
    uint8_t speed_level;
} Bluetooth_Command;

bool BluetoothProtocol_Parse(const char *line, Bluetooth_Command *command);
size_t BluetoothProtocol_FormatAck(char *buffer, size_t capacity,
                                   const Bluetooth_Command *command, bool success);
const char *BluetoothProtocol_CommandName(Bluetooth_CommandType type);

#ifdef __cplusplus
}
#endif
#endif
