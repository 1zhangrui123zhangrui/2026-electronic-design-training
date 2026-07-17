# 两路编码器计数

本模块用两个定时器的 Encoder Mode 同时读取左右 MG310 的 AB 相编码器。每次调用 `DualEncoder_Update()` 后可获得本控制周期增量和累计计数，并可独立反转左右计数方向。

## CubeMX配置

以 `TIM2` 作为左编码器、`TIM4` 作为右编码器为例：

1. 分别选择 `Combined Channels > Encoder Mode`。
2. `Encoder Mode = TI1 and TI2`，CH1/CH2 Polarity 均为 Rising Edge。
3. Prescaler 设为0，Input Filter 先设为 `6~10`，根据示波器波形调整。
4. 两个定时器的 Counter Period 都设为 `65535`。本模块使用16位回绕差值算法，即使TIM2是32位定时器也要这样配置。
5. GPIO设为对应的 `TIMx_CH1/CH2` 复用功能。编码器若是开漏输出，应加外部上拉；若模块输出为5V，先确认电平兼容或进行电平转换。
6. 不需要打开定时器中断，代码在固定控制周期读取计数器。

## 使用方法

```c
#include "dual_encoder.h"

static DualEncoder_Handle encoder;

static void App_EncoderInit(void)
{
    const Encoder_ChannelConfig left = { &htim2, false };
    const Encoder_ChannelConfig right = { &htim4, true };
    if (DualEncoder_Init(&encoder, &left, &right) != ENCODER_OK) Error_Handler();
}

/* 每10ms调用 */
DualEncoder_Update(&encoder);
int32_t left_count = DualEncoder_GetDelta(&encoder, ENCODER_LEFT);
int32_t right_count = DualEncoder_GetDelta(&encoder, ENCODER_RIGHT);
```

必须在 `MX_TIM2_Init()`、`MX_TIM4_Init()` 之后初始化。本模块只负责计数；码盘线数、减速比、轮径和速度单位换算由“车速计算和滤波”模块完成。10ms内计数变化量必须小于32768，否则16位回绕算法会误判方向。
