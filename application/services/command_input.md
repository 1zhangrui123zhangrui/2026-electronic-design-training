# 按键和无线命令

模块把物理按键和HC-05文本命令统一转换为 `Bluetooth_Command`。速度加减键自动限制在1~5档；停止键优先于同一轮扫描中的其他按键。

```c
const CommandInput_Config cfg = {
    .keys = &keys, .wireless = &hc05,
    .key_forward = KEY_FORWARD, .key_reverse = KEY_REVERSE,
    .key_speed_up = KEY_UP, .key_speed_down = KEY_DOWN,
    .key_stop = KEY_STOP, .initial_speed_level = 1U
};
CommandInput_Init(&input, &cfg);

Bluetooth_Command cmd;
bool wireless;
if (CommandInput_Poll(&input, HAL_GetTick(), &cmd, &wireless)) {
    /* 根据cmd.type调用整车状态机；无线命令可回复ACK */
}
```

必须先初始化按键扫描和HC-05。没有使用的按键编号设为 `COMMAND_KEY_UNUSED`。CubeMX配置分别参见这两个底层模块。本模块每1~5ms轮询一次；每次最多返回一条命令，主循环不能长时间阻塞。

按键与无线命令具有同等控制权限，但故障状态下是否接受前进/后退由整车状态机决定。建议只有无线命令发送ACK，按键命令不占用蓝牙链路。
