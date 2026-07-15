# SSD1306 I2C OLED扩展驱动

适用模块：`SSD1306` 控制器、`128x64` 分辨率、4针I2C接口（GND、VCC、SCL、SDA）。不适用于SH1106、SPI版本或其他分辨率。

本模块完全基于自写SSD1306驱动，不依赖u8g2。功能分为三层：

- `ssd1306.c/.h`：SSD1306初始化、绘图、脏页DMA刷新、超时和I2C恢复。
- `ssd1306_fonts.c/.h`：5x7、8x16 ASCII、多字节UTF-8和16x16中文字模。
- `oled_ui.c/.h`：状态页、菜单、消息框、进度条和折线图组件。

## 已实现功能

### SSD1306核心

- I2C初始化、关闭、反初始化和设备应答检查
- 0度/180度旋转、开关屏、对比度和硬件反色
- 1KB绘图帧缓冲和1KB DMA传输快照
- I2C TX DMA、8页状态机、刷新请求合并
- 脏页刷新：只有发生变化的页才发送
- DMA超时检测、HAL错误码记录、失败次数统计
- I2C自动恢复：DMA终止、I2C DeInit/Init、有限次数重试
- 可选用户自定义总线恢复回调

### 图形和字体

- 像素、直线、矩形、圆、位图、进度条
- 5x7 ASCII字体
- 8x16放大ASCII字体
- UTF-8解析
- 内置少量小车界面常用16x16汉字
- 最多追加16个自定义16x16汉字

### UI组件

- 页面切换
- 状态页
- 菜单和选中项
- 消息框和超时返回
- 进度条
- 64点折线图
- 按键事件位图接口

## 接线

以STM32F407VET6的I2C1默认引脚为例：

| OLED引脚 | STM32F407VET6 | 说明 |
|---|---|---|
| `GND` | `GND` | 必须共地 |
| `VCC` | `3.3V` | 推荐3.3V，避免I2C上拉到5V |
| `SCL` / `SCK` | `PB6 / I2C1_SCL` | I2C时钟 |
| `SDA` | `PB7 / I2C1_SDA` | I2C数据 |

断电后接线。不要只依赖STM32内部弱上拉，建议在SCL和SDA分别增加一个 `4.7kΩ` 外部电阻上拉到3.3V。线较长或总线上设备较多时，可根据波形在 `2.2kΩ~4.7kΩ` 范围调整。OLED附近建议放置 `0.1uF + 10uF` 去耦电容。

## CubeMX配置

### I2C1

在 `Connectivity > I2C1` 中选择 `I2C`：

```text
PB6 = I2C1_SCL
PB7 = I2C1_SDA
I2C Speed Mode = Standard Mode
Clock Speed = 100000 Hz
Addressing Mode = 7-bit
Own Address = 0
Dual Address = Disabled
General Call = Disabled
Clock No Stretch Mode = Disabled
```

GPIO必须是Alternate Function Open Drain。整车联调阶段优先使用100kHz；400kHz对上拉电阻、线长、电源噪声和总线电容要求更高，不作为当前默认配置。DMA传输期间CPU仍可运行10ms控制任务，100kHz不会让控制任务等待I2C。

### I2C TX DMA

在 `I2C1 > DMA Settings` 中添加 `I2C1_TX`：

```text
Direction = Memory To Peripheral
Mode = Normal
Peripheral Increment = Disabled
Memory Increment = Enabled
Peripheral Data Width = Byte
Memory Data Width = Byte
Priority = Low 或 Medium
FIFO Mode = Disabled
```

STM32F407上CubeMX通常选择 `DMA1 Stream6 / Channel1`，以CubeMX实际给出的合法映射为准。只需要TX DMA，不需要RX DMA；必须使用Normal模式。

### NVIC

启用：

```text
I2C1 event interrupt
I2C1 error interrupt
DMA1 Stream6 global interrupt（以CubeMX实际分配为准）
```

OLED相关中断建议使用较低优先级，例如6；10ms控制定时器可使用更高优先级，例如3。不要把OLED DMA中断误认为10ms控制定时器中断。数值越小优先级越高。

生成代码后必须确认：

- `MX_DMA_Init()`在`MX_I2C1_Init()`之前调用。
- `hi2c1.hdmatx`已经通过CubeMX生成的`__HAL_LINKDMA()`关联。
- `stm32f4xx_it.c`中保留DMA、`I2C1_EV`和`I2C1_ER`中断处理函数。
- 不要删除`HAL_DMA_IRQHandler()`、`HAL_I2C_EV_IRQHandler()`和`HAL_I2C_ER_IRQHandler()`。
- 如果使用TIM6执行10ms控制任务，确认`TIM6 global interrupt`单独启用并设置为优先级3；`DMA1 Stream6 global interrupt`只是OLED DMA中断。

## 导入文件

将以下三个文件加入工程：

```text
ssd1306.c
ssd1306_fonts.c
oled_ui.c
```

并把本目录加入头文件搜索路径。工程必须启用 `HAL_I2C_MODULE_ENABLED` 和 `HAL_DMA_MODULE_ENABLED`。不要同时加入旧版SSD1306驱动，否则会产生同名函数或类型冲突。

## HAL回调转发

DMA分页状态机依赖以下回调。放在 `main.c` 或统一的用户回调文件中：

```c
static SSD1306_Handle oled;

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    SSD1306_I2C_MasterTxCpltCallback(&oled, hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    SSD1306_I2C_ErrorCallback(&oled, hi2c);
}
```

如果工程中还有其他I2C设备，应在同一个HAL回调中继续调用其他模块的回调。驱动会检查I2C句柄和自身状态。

## 初始化

在 `MX_GPIO_Init()`、`MX_DMA_Init()` 和 `MX_I2C1_Init()` 之后调用：

```c
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "oled_ui.h"

static SSD1306_Handle oled;
static OLED_UI_Handle oled_ui;

static void App_OLED_Init(void)
{
    const SSD1306_Config config = {
        .i2c = &hi2c1,
        .address_7bit = SSD1306_DEFAULT_ADDRESS,
        .timeout_ms = 100U,
        .dma_timeout_ms = 100U,
        .max_recovery_attempts = 3U,
        .rotation = SSD1306_ROTATION_0
    };

    if (SSD1306_Init(&oled, &config) != SSD1306_OK)
        Error_Handler();
    if (!OLED_UI_Init(&oled_ui, &oled))
        Error_Handler();

    SSD1306_Fill(&oled, SSD1306_COLOR_BLACK);
    SSD1306_DrawRectangle(&oled, 0, 0, 128, 64, SSD1306_COLOR_WHITE);
    SSD1306_FontDrawUtf8(&oled, 14, 8, "OLED TEST", SSD1306_FONT_8X16,
                         SSD1306_COLOR_WHITE);
    SSD1306_FontDrawUtf8(&oled, 18, 32, "DMA DIRTY PAGE", SSD1306_FONT_5X7,
                         SSD1306_COLOR_WHITE);
    SSD1306_RequestUpdate(&oled);
}
```

`SSD1306_Init()`会等待上电、检查I2C应答、发送初始化序列并清空屏幕，因此启动阶段会短暂阻塞。这只应发生在闭环控制启动前；运行阶段不要重复调用初始化。

## 运行期调度

每次主循环都可以调用 `SSD1306_Process()`，它本身不等待I2C：

```c
while (1)
{
    uint32_t now = HAL_GetTick();

    App_ControlTask(now); /* 10ms，优先保证控制任务 */

    /* 100ms左右重绘一次，绘图只操作RAM */
    if ((uint32_t)(now - last_oled_ms) >= 100U) {
        last_oled_ms = now;
        SSD1306_Fill(&oled, SSD1306_COLOR_BLACK);
        SSD1306_FontDrawUtf8(&oled, 0, 0, "STATUS", SSD1306_FONT_5X7,
                             SSD1306_COLOR_WHITE);
        SSD1306_FontDrawUtf8(&oled, 0, 16, "SPEED", SSD1306_FONT_8X16,
                             SSD1306_COLOR_WHITE);
        SSD1306_RequestUpdate(&oled);
    }

    /* 处理DMA超时、I2C故障和自动恢复 */
    (void)SSD1306_Process(&oled, now);
}
```

### 脏页刷新行为

驱动比较当前绘图缓冲和最后一次成功显示的 `displayed_frame`：

- 没有变化：`SSD1306_RequestUpdate()`不启动I2C。
- 只有第2页变化：只发送第2页的命令和128字节数据。
- 多页变化：按页发送变化页。
- DMA发送期间继续绘图：当前发送使用快照，下一次请求发送新的绘图缓冲。

因此状态栏只改变一小部分内容时，I2C占用会明显低于整屏刷新。

### 超时和自动恢复

默认 `dma_timeout_ms=100`，建议设置为大于最慢一页传输时间的5倍。400kHz下一页通常小于5ms，100ms有足够余量。超时或I2C Error中断后：

1. 驱动记录 `HAL_I2C_GetError()`。
2. 进入错误状态，不在中断里执行复杂恢复。
3. 主循环的 `SSD1306_Process()`调用 `HAL_DMA_Abort()`、`HAL_I2C_DeInit()`和`HAL_I2C_Init()`。
4. 自动重新发送当前绘图帧，最多重试 `max_recovery_attempts` 次。

如果I2C外设本身因SDA被从设备拉低而无法恢复，建议注册用户总线恢复回调，用GPIO手动输出最多9个SCL脉冲，再产生STOP并重新调用 `HAL_I2C_Init()`：

CubeMX生成的I2C初始化函数通常会把PB6/PB7配置为复用开漏。恢复时需要临时切换到GPIO开漏，输出时钟脉冲，再恢复I2C复用：

```c
static bool App_OLED_Recovery(SSD1306_Handle *display, void *context)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t i;
    (void)display;
    (void)context;

    HAL_I2C_DeInit(&hi2c1);

    /* PB6=SCL、PB7=SDA，先释放SDA并把SCL设为开漏输出 */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);

    /* 从机卡在半字节时，用最多9个SCL脉冲把它移回空闲 */
    for (i = 0U; i < 9U && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET; ++i) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1U);
    }

    /* SCL为高时拉低再释放SDA，形成STOP */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);

    MX_I2C1_Init();
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET;
}

SSD1306_SetBusRecoveryCallback(&oled, App_OLED_Recovery);
```

如果你的CubeMX引脚不是PB6/PB7，必须把示例中的GPIO端口和引脚替换成实际I2C引脚。恢复函数只在主循环的 `SSD1306_Process()` 中执行，不在中断里调用。若使用FreeRTOS，恢复函数中的短延时应改为任务级延时，并保证I2C总线有互斥锁。

回调运行在主循环的 `SSD1306_Process()`上下文，不在中断中；可以执行有限的GPIO恢复，但不能使用无限等待。9个脉冲和STOP恢复是处理SDA被从机拉低的关键步骤，仅调用 `HAL_I2C_DeInit()`/`HAL_I2C_Init()`不一定能释放物理总线。

## 多字体和中文字库

### ASCII字体

```c
SSD1306_FontDrawAscii(&oled, 0, 0, "123.45", SSD1306_FONT_5X7,
                      SSD1306_COLOR_WHITE);
SSD1306_FontDrawAscii(&oled, 0, 16, "SPEED", SSD1306_FONT_8X16,
                      SSD1306_COLOR_WHITE);
```

### UTF-8和中文

```c
SSD1306_FontDrawUtf8(&oled, 0, 0, "速度 电压 状态",
                     SSD1306_FONT_16X16_CHINESE,
                     SSD1306_COLOR_WHITE);
```

当前内置的是少量常用汉字，适合测试。查询某字是否存在：

```c
if (SSD1306_FontHasChinese(0x901F)) { /* 速 */ }
```

追加自定义16x16汉字时，每个 `rows` 元素代表一行，最高位对应最左像素：

```c
static const SSD1306_Glyph16 glyph = {
    .unicode = 0x6D4B, /* 测 */
    .rows = {
        0x0000, 0x1FF8, 0x1008, 0x17E8, 0x1408, 0x17E8, 0x1008, 0x1FF8,
        0x0440, 0x0A50, 0x1118, 0x2004, 0x0000, 0x0000, 0x0000, 0x0000
    }
};
SSD1306_FontAddGlyph16(&glyph);
```

完整中文字库不建议直接写入C文件。建议使用PC端字模工具只生成项目用到的汉字，转换成 `SSD1306_Glyph16`数组后加入Flash；这样比完整GB2312字库节省大量Flash。

## UI组件库

UI层不访问HAL，只负责绘制和页面状态：

```c
const char *items[] = {"RUN", "SET SPEED", "CALIBRATE", "ABOUT"};
OLED_UI_SetMenu(&oled_ui, "MENU", items, 4U);
OLED_UI_Render(&oled_ui, HAL_GetTick());
SSD1306_RequestUpdate(&oled);

OLED_UI_ChartPush(&oled_ui, current_speed_x100);
OLED_UI_SetChartRange(&oled_ui, 0, 100);
OLED_UI_SetPage(&oled_ui, OLED_UI_PAGE_CUSTOM);
OLED_UI_RenderChart(&oled_ui, "SPEED CHART");
SSD1306_RequestUpdate(&oled);
```

组件包括：页面切换、菜单选中、消息框、状态页、进度条和64点折线图。按键模块产生事件后，可以转换为 `OLED_UI_EVENT_UP/DOWN/SELECT/BACK`：

```c
OLED_UI_PostEvent(&oled_ui, OLED_UI_EVENT_DOWN);
OLED_UI_Event event = OLED_UI_TakeEvents(&oled_ui);
OLED_UI_HandleEvent(&oled_ui, event);
```

`OLED_UI_HandleEvent()`内置菜单上下循环、5行可视滚动和返回状态页。确认键和业务动作仍由应用层根据当前选中项处理。组件库是轻量示例，适合电赛页面。不要在UI渲染函数里调用 `SSD1306_UpdateScreen()`或任何HAL函数；渲染完成后由应用层统一调用 `SSD1306_RequestUpdate()`。

## 监控和故障诊断

```c
uint32_t ok_count = SSD1306_GetCompletedUpdateCount(&oled);
uint32_t fail_count = SSD1306_GetFailedUpdateCount(&oled);
uint32_t hal_error = SSD1306_GetHalErrorCode(&oled);

if (SSD1306_GetTransferState(&oled) == SSD1306_TRANSFER_ERROR) {
    SSD1306_ClearError(&oled);
}
```

常见HAL错误宏包括 `HAL_I2C_ERROR_AF`（无应答）、`HAL_I2C_ERROR_BERR`（总线错误）、`HAL_I2C_ERROR_ARLO`（仲裁丢失）和 `HAL_I2C_ERROR_DMA`（DMA错误）。

## 常见故障

- 初始化失败：检查3.3V、共地、SCL/SDA和地址；常见地址为 `0x3C`，少数为 `0x3D`。
- 只发送第一页：确认I2C Event、I2C Error和DMA Stream中断已启用，并且回调正确转发。
- DMA一直Busy：确认I2C TX DMA为Normal模式，`hi2c1.hdmatx`已经关联。
- 频繁恢复：检查SDA/SCL上拉、电源去耦、线长和DMA Stream冲突；可以先降到100kHz。
- 屏幕错位：模块可能是SH1106，不要继续使用SSD1306初始化序列。
- 中文显示为问号：对应Unicode字模未加入内置或自定义字库。
