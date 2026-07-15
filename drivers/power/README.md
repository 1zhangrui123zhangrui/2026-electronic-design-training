# 电压检测与保护

模块读取ADC分压值，换算6S电池电压，进行一阶低通滤波，并给出正常、低电警告、严重欠压、过压和传感器错误状态。严重欠压时 `VoltageMonitor_DriveAllowed()` 返回false，上层状态机应停止电机并让TB6612进入待机。

## 分压电路

推荐从电池正极经 `120kΩ` 接ADC，ADC经 `15kΩ` 接地，并在ADC与地之间并联 `100nF`：

```text
25.2V -> 120k -> ADC -> 15k -> GND
                     |--100nF--|
```

满电时ADC约为 `25.2*15/(120+15)=2.80V`，留有余量。电阻建议1%精度，最终用万用表实测后修正电阻值或 `vdda`。该软件保护不能代替6S电池BMS、保险丝和硬件断电保护。

## CubeMX配置

1. 选择一个ADC输入，例如 `ADC1_IN10`，Resolution设为12-bit，Data Alignment设为Right。
2. Scan和Continuous Conversion均可关闭，软件每50~100ms触发一次。
3. 通道 Sampling Time 设为 `480 Cycles`，适应高阻分压网络。
4. 不需要DMA和ADC中断。
5. ADC引脚保持Analog模式、No pull。

## 使用方法

```c
#include "voltage_monitor.h"
static VoltageMonitor_Handle battery;

const VoltageMonitor_Config cfg = {
    .adc = &hadc1,
    .vdda = 3.30f,
    .divider_top_ohm = 120000.0f,
    .divider_bottom_ohm = 15000.0f,
    .filter_alpha = 0.15f,
    .warning_voltage = 19.2f,
    .critical_voltage = 18.0f,
    .overvoltage = 25.5f,
    .hysteresis = 0.4f,
    .adc_timeout_ms = 5U
};
VoltageMonitor_Init(&battery, &cfg);

/* 每100ms调用 */
if (VoltageMonitor_Sample(&battery) != VOLTAGE_OK ||
    !VoltageMonitor_DriveAllowed(&battery)) {
    TB6612_EnterStandby(&htb6612);
}
```

阈值应根据电池类型、BMS和负载压降确认。电机启动时电压会瞬间下降，滤波与回差可减少状态抖动，但严重欠压不应仅靠软件延时掩盖。
