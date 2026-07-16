# HC-05通用蓝牙串口模块

本模块面向STM32F407 HAL，支持HC-05普通透明传输、完整AT参数配置、连接状态检测、UART中断接收、可选异步TX DMA、文本行读取、CRC16二进制帧和运行统计。旧版接口 `HC05_Init()`、`HC05_Send()`、`HC05_ReadLine()`继续兼容。

## 功能

- 256字节RX环形缓冲区
- UART逐字节中断接收和自动重新挂载
- 阻塞发送、异步中断发送和可选TX DMA
- 异步发送超时和HAL错误恢复
- KEY引脚控制数据/AT模式
- STATE引脚连接状态和状态变化回调
- AT命令、名称、密码、角色、串口参数和复位配置
- 任意分隔符读取、文本行读取、字节Peek
- `AA 55 + 类型 + 长度 + 载荷 + CRC16`二进制帧
- 收发字节、溢出、UART错误、超时和CRC错误统计

## 接线

以下以常见带底板HC-05和STM32F407VET6的USART2为例：

| HC-05 | STM32F407VET6 | 说明 |
|---|---|---|
| `VCC` | `5V`或模块标注电压 | 带稳压底板通常支持3.6~6V；裸模块只能3.3V |
| `GND` | `GND` | 必须共地 |
| `TXD` | `PA3 / USART2_RX` | HC-05发送到STM32接收 |
| `RXD` | `PA2 / USART2_TX` | STM32发送到HC-05接收端；3.3V逻辑安全 |
| `KEY/EN` | 示例 `PC4` | 可选，高电平进入完整AT模式 |
| `STATE` | 示例 `PC5` | 可选，常见底板连接后输出高电平 |

HC-05的RXD逻辑按为3.3V设计。STM32F407输出3.3V，可直接连接；不要把5V UART TX直接连接HC-05 RXD。不同底板的 `KEY/EN`、`STATE`定义可能不同，应核对丝印和原理图。

## CubeMX数据模式配置

。 `USART2 > Asynchronous` 设置。

```text
Baud Rate = 9600（必须与模块当前数据模式波特率一致）
Word Length = 8 Bits
Parity = None
Stop Bits = 1
Hardware Flow Control = None
Over Sampling = 16
```

启用 `USART2 global interrupt`。本驱动RX使用逐字节中断，不需要RX DMA。GPIO由CubeMX配置为USART复用功能。

KEY示例引脚PC4配置为GPIO Output、初始低电平；STATE示例引脚PC5配置为GPIO Input、No Pull。STATE没有连接时，在配置结构中将端口设为 `NULL`、引脚设为0。

## 可选TX DMA

不启用TX DMA时，`HC05_SendAsync()`自动使用 `HAL_UART_Transmit_IT()`，只需要USART全局中断。

需要TX DMA时，在USART的DMA Settings中添加TX。

```text
Direction = Memory To Peripheral
Mode = Normal
Peripheral Increment = Disabled
Memory Increment = Enabled
Peripheral Data Width = Byte
Memory Data Width = Byte
Priority = Low
FIFO Mode = Disabled
```

同时启用对应DMA Stream global interrupt，并在配置中设置 `.use_tx_dma=true`。

### 与OLED DMA的冲突

STM32F407上常见映射：

```text
I2C1_TX     -> DMA1 Stream6 / Channel1
USART2_TX   -> DMA1 Stream6 / Channel4
```

同一个DMA Stream不能同时分配给两个外设。若工程已经使用I2C1_TX DMA驱动OLED，建议采用以下方案之一。

1. HC-05设置 `.use_tx_dma=false`，使用UART中断异步发送。
2. HC-05改用USART1或USART3，并选择不冲突的DMA Stream。
3. 重新规划OLED所用I2C实例。

不要仅因为Channel不同就同时占用DMA1 Stream6。

## 初始化

### 兼容旧接口

```c
static HC05_Handle hc05;

if (HC05_Init(&hc05, &huart2) != HC05_OK)
    Error_Handler();
```

旧接口使用UART中断异步发送、无KEY和STATE引脚，TX超时默认100ms。

### 完整配置

```c
static HC05_Handle hc05;

const HC05_Config config = {
    .uart = &huart2,
    .key_port = GPIOC,
    .key_pin = GPIO_PIN_4,
    .key_active_high = true,
    .state_port = GPIOC,
    .state_pin = GPIO_PIN_5,
    .state_active_high = true,
    .use_tx_dma = false, /* 与I2C1_TX DMA共存时保持false */
    .tx_timeout_ms = 200U,
    .rx_retry_ms = 10U
};

if (HC05_InitWithConfig(&hc05, &config) != HC05_OK)
    Error_Handler();
```

必须在 `MX_GPIO_Init()`、`MX_USART2_UART_Init()`以及可选的 `MX_DMA_Init()`之后初始化。

## HAL回调

以下回调必须转发：

```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    HC05_RxCpltCallback(&hc05, huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    HC05_TxCpltCallback(&hc05, huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    HC05_ErrorCallback(&hc05, huart);
}
```

工程有多个UART模块时，可在同一个HAL回调中调用各模块回调；HC-05会检查UART句柄。

## 主循环维护

```c
while (1)
{
    uint32_t now = HAL_GetTick();
    (void)HC05_Process(&hc05, now);

    /* 其他非阻塞任务 */
}
```

`HC05_Process()`负责重新挂载异常中断接收、异步TX超时和STATE连接状态变化。它不等待串口数据。

## 普通透明传输

### 文本行接口

手机或电脑发送的每条命令以 `\r\n` 或 `\n`结束。

```c
char line[64];

if (HC05_ReadLine(&hc05, line, sizeof(line)) > 0U) {
    if (strcmp(line, "LED ON") == 0) {
        /* 执行动作 */
    }
}
```

### 阻塞发送

```c
HC05_SendString(&hc05, "HELLO\r\n", 100U);
```

适合初始化、短AT命令或不要求实时性的场景。

### 非阻塞发送

```c
if (!HC05_IsTxBusy(&hc05)) {
    HC05_SendStringAsync(&hc05, "DATA READY\r\n");
}
```

异步接口会将数据复制到内存；256字节TX缓冲区，调用返回后原始数据可以修改。发送完成后由 `HAL_UART_TxCpltCallback()`释放Busy状态。

## 连接状态

```c
static void App_HC05_ConnectionChanged(HC05_Handle *handle,
                                       bool connected,
                                       void *context)
{
    (void)handle;
    (void)context;
    bluetooth_connected = connected;
}

HC05_SetCallbacks(&hc05, NULL,
                  App_HC05_ConnectionChanged, NULL);
```

主循环调用 `HC05_Process()`后，STATE脚变化会触发回调。没有连接STATE脚时，`HC05_GetConnectionState()`返回 `HC05_CONNECTION_UNKNOWN`。

## AT模式

### 完整AT模式进入方法

常见HC-05完整AT模式要求：

1. 模块断电压
2. KEY/EN保持高电平。
3. 模块重新上电压
4. STM32 UART配置为 `38400、8N1`。
5. 调用 `HC05_SetMode(&hc05, HC05_MODE_AT)`。

仅在模块上电后拉高KEY，部分固件只能进入受限AT模式，命令和波特率可能不同。AT模式默认38400并不等于数据模式波特率。

```c
char response[HC05_AT_RESPONSE_SIZE];

HC05_SetMode(&hc05, HC05_MODE_AT);

if (HC05_ATCommand(&hc05, "AT", response,
                   sizeof(response), 1000U) == HC05_OK) {
    /* 模块回复OK */
}

HC05_ATCommand(&hc05, "AT+VERSION?", response,
               sizeof(response), 1000U);
HC05_ATSetName(&hc05, "STM32-BT", 1000U);
HC05_ATSetPassword(&hc05, "1234", 1000U);
HC05_ATSetRole(&hc05, HC05_ROLE_SLAVE, 1000U);
HC05_ATSetUart(&hc05, 115200U, 0U, 0U, 1000U);
HC05_ATReset(&hc05, 1000U);
```

`AT+UART`参数中：stop bits `0=1位；1=2位`；parity `0=无；1=奇；2=偶`。修改模块波特率后，STM32 UART必须同步修改并重新初始化。

不同HC-05兼容固件的AT命令格式可能略有差异。如果返回ERROR，应先用串口工具手工确认该固件支持的命令，再调用封装函数。

## CRC16二进制帧

透明串口没有消息边界或校验。模块提供可选帧格式。

```text
0xAA 0x55 TYPE LENGTH PAYLOAD CRC_LOW CRC_HIGH
```

CRC使用 `CRC-16/CCITT-FALSE`：初值为 `0xFFFF`、多项式 `0x1021`，计算范围是TYPE、LENGTH和PAYLOAD。

### 发送帧

```c
uint8_t payload[] = {0x10, 0x20, 0x30};

HC05_SendFrameAsync(&hc05, 0x01,
                    payload, sizeof(payload));
```

### 接收帧

```c
HC05_Frame frame;
HC05_Status status = HC05_TryReadFrame(&hc05, &frame);

if (status == HC05_OK) {
    /* frame.type、frame.length、frame.payload */
} else if (status == HC05_ERROR_CRC) {
    /* 数据被破坏 */
}
```

`HC05_ERROR_BUSY`表示当前还没有完整帧，不是故障。最大载荷为64字节。

## 统计和诊断

```c
const HC05_Statistics *statistics = HC05_GetStatistics(&hc05);

uint32_t rx_bytes = statistics->rx_bytes;
uint32_t overflows = statistics->rx_overflows;
uint32_t uart_errors = statistics->uart_errors;
uint32_t crc_errors = statistics->crc_errors;
uint32_t hal_error = HC05_GetLastHalError(&hc05);
```

常见问题：

- 完全收不到数据：检查TX/RX是否交叉、共地、波特率和USART全局中断。
- 接收乱码：两端波特率或校验位不一致。
- RX溢出：主循环读取太慢，应提高处理频率或降低发送速率。
- 异步TX始终Busy：检查 `HAL_UART_TxCpltCallback()`是否转发；DMA模式还要检查DMA Stream中断。
- AT命令无回复：确认KEY在上电前已经拉高，并使用38400、8N1。
- STATE状态相反：切换 `.state_active_high`。
- OLED和USART2 DMA冲突：关闭HC-05 TX DMA或更换UART/DMA映射。
