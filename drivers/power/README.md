# 电压检测与保护

本模块读取 ADC 分压值，换算被监测节点的实际电压，进行一阶低通滤波，并输出正常、低压警告、严重欠压、过压和传感器错误状态。严重欠压、过压或 ADC 错误时，`VoltageMonitor_DriveAllowed()` 返回 `false`，上层应锁存故障、停止电机并让 TB6612 进入待机。

## 1. D153B ADC实际监测位置

D153B 板载 `10kΩ + 1kΩ` 分压，`ADC` 引脚电压约为：

```text
D153B_ADC = D153B_VM / 11
```

当前供电连接是：

```text
6S锂电池 -> LM2596 -> 12V -> D153B VM
```

因此 D153B 的 ADC 监测的是降压后的12V电机母线，不是6S电池包。它可以检测 LM2596 掉压、过载、电机启动造成的母线跌落和接线故障，但 LM2596 正常稳压时，无法从12V输出反推出6S剩余电量。

如果需要真正的6S电池欠压保护，必须在 LM2596 输入侧，也就是电池正极处增加独立分压电路。软件欠压保护不能代替6S电池 BMS、保险丝和硬件断电保护。

## 2. 方案A：监测D153B的12V母线

### 2.1 接线

| D153B | STM32F407VET6示例 | 说明 |
|---|---|---|
| `ADC` | `PB1 / ADC1_IN9` | 板载1/11分压输出 |
| `GND1` | STM32 `GND` | 必须共地 |

`PB1` 避开当前 ICM-42688、OLED、HC-05 和 TB6612 控制引脚。如果实际工程已占用 PB1，可以更换其他 ADC 输入并同步修改 CubeMX。

### 2.2 参数示例

```c
const VoltageMonitor_Config supply_cfg = {
    .adc = &hadc1,
    .vdda = 3.30f,
    .divider_top_ohm = 10000.0f,
    .divider_bottom_ohm = 1000.0f,
    .filter_alpha = 0.15f,
    .warning_voltage = 10.8f,
    .critical_voltage = 10.0f,
    .overvoltage = 13.5f,
    .hysteresis = 0.3f,
    .adc_timeout_ms = 2U
};
```

这些阈值用于12V母线初测，不是6S电池欠压阈值。最终应记录 MG310 启动和稳态时的实际 VM 波形，再根据 LM2596、电机额定电压和允许压降调整。

## 3. 方案B：监测6S电池包

从 LM2596 输入侧增加以下分压：

```text
6S正极(最高25.2V) -> 120kΩ -> ADC -> 15kΩ -> GND
                                      |--100nF--|
```

满电时 ADC 约为：

```text
25.2 * 15 / (120 + 15) = 2.80V
```

对应参数示例：

```c
const VoltageMonitor_Config battery_cfg = {
    .adc = &hadc1,
    .vdda = 3.30f,
    .divider_top_ohm = 120000.0f,
    .divider_bottom_ohm = 15000.0f,
    .filter_alpha = 0.15f,
    .warning_voltage = 19.2f,
    .critical_voltage = 18.0f,
    .overvoltage = 25.5f,
    .hysteresis = 0.4f,
    .adc_timeout_ms = 2U
};
```

阈值必须结合电芯类型、BMS截止电压、负载压降和比赛安全要求确认。电阻建议使用1%精度，并用万用表对多个电压点标定 `vdda` 或分压比。

## 4. CubeMX配置

以 `PB1 / ADC1_IN9` 为例：

1. 将 PB1 设置为 `ADC1_IN9`，GPIO自动进入 Analog、No pull。
2. ADC Resolution 设置为 `12-bit`，Data Alignment 设置为 `Right`。
3. 单通道轮询时关闭 Scan 和 Continuous Conversion。
4. Sampling Time 建议设置为 `480 Cycles`，适应较高阻值分压网络。
5. 低优先级单模块测试可以不启用 DMA 和 ADC 中断。

`VoltageMonitor_Sample()` 使用阻塞轮询，最长会等待 `adc_timeout_ms`。整车10ms控制周期内不要直接调用可能阻塞数毫秒的采样函数。整车推荐让 ADC 由低优先级定时任务或 DMA 每 `50~100ms` 采样一次，采样完成后调用：

```c
VoltageMonitor_UpdateRaw(&supply_monitor, adc_raw);
```

这样速度控制周期只读取最近一次状态，不等待 ADC。

## 5. 初始化和保护联动

```c
static VoltageMonitor_Handle supply_monitor;

if (VoltageMonitor_Init(&supply_monitor, &supply_cfg) != VOLTAGE_OK) {
    Error_Handler();
}

/* 每50~100ms更新一次，单模块测试可使用阻塞接口 */
if (VoltageMonitor_Sample(&supply_monitor) != VOLTAGE_OK) {
    WheelSpeedControl_SetSafetyInputs(
        &wheel_loop, false, temperature_ok, current_ok);
}

/* 10ms控制周期只读取状态 */
WheelSpeedControl_SetSafetyInputs(
    &wheel_loop,
    VoltageMonitor_DriveAllowed(&supply_monitor),
    temperature_ok,
    current_ok);
```

第一次有效 ADC 样本到来前状态为 `VOLTAGE_SENSOR_ERROR`，驱动不应启动。电机启动时电压会瞬间下降，一阶滤波和回差可以减少临界点抖动，但不能为了掩盖真实欠压而设置过重滤波或过长延迟。

## 6. 校准

1. 断开电机，使用可调电源给被测节点输入多个已知电压。
2. 同时记录万用表电压、ADC原始值和软件换算值。
3. 修正 `vdda` 或实测的上下分压电阻值。
4. 接入电机后记录空载启动、落地启动和正常行驶时的最低电压。
5. 验证严重欠压时速度闭环故障锁存、PWM清零且 STBY 拉低。

D153B ADC 只能提供电压信息。电流检测需要额外采样电阻和放大器或独立电流传感器；过热软件检测需要额外 NTC 或温度传感器。
