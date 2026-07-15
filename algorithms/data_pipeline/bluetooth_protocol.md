# 蓝牙通信协议

HC-05只提供透明串口，本模块定义上位机与小车之间的文本命令。每条命令以 `\r\n` 或 `\n`结束，不区分大小写。

| 命令 | 功能 | 示例回复 |
|---|---|---|
| `F` / `FORWARD` | 前进 | `OK,FORWARD` |
| `B` / `REVERSE` | 后退 | `OK,REVERSE` |
| `S` / `STOP` | 停车 | `OK,STOP` |
| `S1`~`S5` | 设置五档速度 | `OK,SET_LEVEL,3` |
| `LEVEL 1`~`LEVEL 5` | 设置五档速度 | `OK,SET_LEVEL,1` |
| `STATUS?` | 请求状态 | 由应用层回复状态帧 |
| `CLEAR` | 故障清除请求 | `OK,CLEAR_FAULT` |
| `PING` | 链路测试 | `OK,PING` |

```c
Bluetooth_Command command;
if (BluetoothProtocol_Parse(line, &command)) {
    char ack[40];
    size_t n = BluetoothProtocol_FormatAck(ack, sizeof(ack), &command, true);
    HC05_Send(&hc05, (uint8_t *)ack, (uint16_t)n, 20U);
}
```

本模块无CubeMX配置，串口配置参见“HC-05串口收发”。文本协议便于竞赛现场串口调试；它没有校验和，不适合强干扰下的大数据传输。控制命令必须采用白名单解析，未知文本不得改变车辆状态。
