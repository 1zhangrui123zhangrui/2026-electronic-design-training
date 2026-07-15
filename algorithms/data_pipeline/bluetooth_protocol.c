#include "bluetooth_protocol.h"
#include <stdio.h>
#include <string.h>

static char BT_Upper(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

bool BluetoothProtocol_Parse(const char *line, Bluetooth_Command *command)
{
    char text[32];
    size_t length = 0U;
    if (line == NULL || command == NULL) return false;
    while (*line == ' ' || *line == '\t') ++line;
    while (*line != '\0' && *line != '\r' && *line != '\n' && length + 1U < sizeof(text))
        text[length++] = BT_Upper(*line++);
    while (length > 0U && (text[length - 1U] == ' ' || text[length - 1U] == '\t')) --length;
    text[length] = '\0';
    command->type = BT_COMMAND_NONE;
    command->speed_level = 0U;

    if (strcmp(text, "F") == 0 || strcmp(text, "FORWARD") == 0) command->type = BT_COMMAND_FORWARD;
    else if (strcmp(text, "B") == 0 || strcmp(text, "BACK") == 0 || strcmp(text, "REVERSE") == 0) command->type = BT_COMMAND_REVERSE;
    else if (strcmp(text, "S") == 0 || strcmp(text, "STOP") == 0) command->type = BT_COMMAND_STOP;
    else if (strcmp(text, "STATUS") == 0 || strcmp(text, "STATUS?") == 0) command->type = BT_COMMAND_STATUS;
    else if (strcmp(text, "CLEAR") == 0 || strcmp(text, "CLEAR_FAULT") == 0) command->type = BT_COMMAND_CLEAR_FAULT;
    else if (strcmp(text, "PING") == 0) command->type = BT_COMMAND_PING;
    else if (length == 2U && text[0] == 'S' && text[1] >= '1' && text[1] <= '5') {
        command->type = BT_COMMAND_SET_LEVEL;
        command->speed_level = (uint8_t)(text[1] - '0');
    } else if (length == 7U && memcmp(text, "LEVEL ", 6U) == 0 && text[6] >= '1' && text[6] <= '5') {
        command->type = BT_COMMAND_SET_LEVEL;
        command->speed_level = (uint8_t)(text[6] - '0');
    }
    return command->type != BT_COMMAND_NONE;
}

const char *BluetoothProtocol_CommandName(Bluetooth_CommandType type)
{
    switch (type) {
    case BT_COMMAND_FORWARD: return "FORWARD";
    case BT_COMMAND_REVERSE: return "REVERSE";
    case BT_COMMAND_STOP: return "STOP";
    case BT_COMMAND_SET_LEVEL: return "SET_LEVEL";
    case BT_COMMAND_STATUS: return "STATUS";
    case BT_COMMAND_CLEAR_FAULT: return "CLEAR_FAULT";
    case BT_COMMAND_PING: return "PING";
    default: return "NONE";
    }
}

size_t BluetoothProtocol_FormatAck(char *buffer, size_t capacity,
                                   const Bluetooth_Command *command, bool success)
{
    int written;
    if (buffer == NULL || capacity == 0U || command == NULL) return 0U;
    if (command->type == BT_COMMAND_SET_LEVEL) {
        written = snprintf(buffer, capacity, "%s,%s,%u\r\n", success ? "OK" : "ERR",
                           BluetoothProtocol_CommandName(command->type), command->speed_level);
    } else {
        written = snprintf(buffer, capacity, "%s,%s\r\n", success ? "OK" : "ERR",
                           BluetoothProtocol_CommandName(command->type));
    }
    return written > 0 && (size_t)written < capacity ? (size_t)written : 0U;
}
