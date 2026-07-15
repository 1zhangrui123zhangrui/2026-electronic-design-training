# SSD1306 I2C OLED驱动

适用模块：`SSD1306` 控制器、`128x64` 分辨率、4针I2C接口（GND、VCC、SCL、SDA）。不适用于SH1106或SPI版本。

驱动提供初始化、开关屏幕、对比度、硬件反色、清屏、像素、直线、空心/实心矩形、字符和字符串。绘图先修改1KB帧缓冲，调用 `SSD1306_UpdateScreen()` 后才会出现在屏幕上。

## 接线

以 STM32F407VET6 的 `I2C1` 默认复用引脚为例：

| OLED引脚 | STM32F407VET6 | 说明 |
|---|---|---|
| `GND` | `GND` | 必须共地 |
| `VCC` | `3.3V` | 推荐3.3V，避免I2C上拉到5V |
| `SCL` / `SCK` | `PB6` (`I2C1_SCL`) | I2C时钟 |
| `SDA` | `PB7` (`I2C1_SDA`) | I2C数据 |

接线时先断电。不要把4针I2C模块与7针SPI模块的引脚定义混用。多数OLED小板自带SCL/SDA上拉电阻；如果没有，在SCL和SDA各接一个 `4.7kΩ` 到 `3.3V`。

## CubeMX配置

1. 在 `Connectivity > I2C1` 中选择 `I2C`。
2. 确认 `PB6=I2C1_SCL`、`PB7=I2C1_SDA`。如果引脚冲突，可使用CubeMX给出的其他I2C实例并修改代码配置句柄。
3. 将 `I2C Speed Mode` 先设为 `Standard Mode`，Clock Speed设为 `100000Hz`。显示正常后可以改为 `Fast Mode 400000Hz`。
4. Addressing Mode设为 `7-bit`，Own Address设为0，Dual Address关闭，General Call关闭，Clock Stretching保持启用。
5. GPIO由CubeMX配置为Alternate Function Open Drain。模块没有上拉时增加外部4.7kΩ上拉，不要改成推挽输出。
6. 本驱动使用阻塞式HAL发送，不需要启用I2C中断和DMA。
7. 生成代码，确认 `MX_I2C1_Init()` 和全局句柄 `hi2c1` 已生成。

## 导入文件

将 `ssd1306.c` 加入工程源文件编译列表，将本目录加入头文件搜索路径。代码直接包含 `stm32f4xx_hal.h`，工程必须启用HAL I2C模块。

## 最小测试程序

在 `main.c` 的用户代码区加入：

```c
/* USER CODE BEGIN Includes */
#include "ssd1306.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
static SSD1306_Handle oled;
/* USER CODE END PV */
```

在 `MX_GPIO_Init()` 和 `MX_I2C1_Init()` 之后初始化：

```c
/* USER CODE BEGIN 2 */
const SSD1306_Config oled_config = {
    .i2c = &hi2c1,
    .address_7bit = SSD1306_DEFAULT_ADDRESS,
    .timeout_ms = 100U,
    .rotation = SSD1306_ROTATION_0
};

if (SSD1306_Init(&oled, &oled_config) != SSD1306_OK)
{
    Error_Handler();
}

SSD1306_Fill(&oled, SSD1306_COLOR_BLACK);
SSD1306_DrawRectangle(&oled, 0, 0, 128, 64, SSD1306_COLOR_WHITE);
SSD1306_SetCursor(&oled, 16, 8);
SSD1306_WriteString(&oled, "OLED TEST", 2, SSD1306_COLOR_WHITE);
SSD1306_SetCursor(&oled, 22, 34);
SSD1306_WriteString(&oled, "I2C 100K", 1, SSD1306_COLOR_WHITE);
SSD1306_SetCursor(&oled, 34, 48);
SSD1306_WriteString(&oled, "READY", 1, SSD1306_COLOR_WHITE);

if (SSD1306_UpdateScreen(&oled) != SSD1306_OK)
{
    Error_Handler();
}
/* USER CODE END 2 */
```

程序运行后应看到边框和三行英文。驱动内置5x7字符，支持数字、英文字母（小写会转换为大写）、空格、`- . : % / ?`。不支持中文点阵。

动态显示数字时可以先用 `snprintf()` 格式化：

```c
char text[24];
snprintf(text, sizeof(text), "SPEED:%.2F", car_speed);
SSD1306_FillRectangle(&oled, 0, 32, 128, 16, SSD1306_COLOR_BLACK);
SSD1306_SetCursor(&oled, 0, 32);
SSD1306_WriteString(&oled, text, 1, SSD1306_COLOR_WHITE);
SSD1306_UpdateScreen(&oled);
```

使用浮点 `snprintf` 时需要在STM32CubeIDE链接设置中启用 `Use float with printf`。调试阶段建议每100ms以内刷新一次，没必要在1ms循环中持续刷新整屏。

## 常见故障

- 初始化进入 `Error_Handler()`：先检查供电和共地，再确认地址。常见地址是 `0x3C`，少数模块为 `0x3D`。
- I2C始终无应答：检查SCL/SDA是否接反、是否有3.3V上拉，以及CubeMX是否选择了实际引脚。
- 屏幕有亮点但内容错位：模块可能是SH1106，不应继续使用SSD1306初始化参数。
- 内容上下或左右颠倒：将 `rotation` 改为 `SSD1306_ROTATION_180`。
- 屏幕偶尔花屏：先降到100kHz，缩短杜邦线，并在OLED供电附近增加 `0.1uF + 10uF` 去耦电容。
