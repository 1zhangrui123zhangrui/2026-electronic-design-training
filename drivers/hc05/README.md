# HC-05串口收发

模块使用HAL串口中断逐字节接收，并存入256字节环形缓冲区；主循环可非阻塞读取字节或完整文本行。发送采用阻塞式HAL发送，适合短控制命令和20~50ms一次的VOFA遥测。

## CubeMX配置

1. 启用一个UART，例如 `USART2 > Asynchronous`。
2. 正常通信模式常用 `9600 Baud、8 data bits、No parity、1 stop bit、No flow control`。波特率必须与HC-05当前配置一致。
3. 打开 `USART2 global interrupt`，设置合理优先级。
4. TX设为复用推挽，RX设为复用输入；不需要DMA。
5. HC-05的TX接STM32 RX，HC-05 RX接STM32 TX，GND共地。裸模块使用3.3V供电；带底板模块的供电以板上标识为准。信号电平按3.3V设计。

## 初始化和回调

```c
#include "hc05.h"
static HC05_Handle hc05;

/* MX_USART2_UART_Init()之后 */
if (HC05_Init(&hc05, &huart2) != HC05_OK) Error_Handler();

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    HC05_RxCpltCallback(&hc05, huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    HC05_ErrorCallback(&hc05, huart);
}
```

若工程中还有其他串口模块，各自的回调函数都可以在HAL总回调中调用，它们会检查UART句柄。

```c
char line[64];
if (HC05_ReadLine(&hc05, line, sizeof(line)) > 0U) {
    /* 处理以\\n结束的命令 */
}
HC05_SendString(&hc05, "OK\r\n", 20U);
```

手机或电脑发送的每条命令必须以换行符结束。缓冲区满时新字节会被丢弃，并增加 `overflow_count`；主循环应及时读取。VOFA高速发送若占用时间过长，可在整车联调阶段再将发送接口换为DMA，接收接口无需改变。
