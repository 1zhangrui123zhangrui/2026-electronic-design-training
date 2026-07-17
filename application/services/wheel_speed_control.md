# 左右轮速度闭环

本模块包含左右两个独立速度 PI/PID，并将左右目标线速度转换为 TB6612 的 `-100~100%` 带符号占空比。模块负责执行器控制和软件安全，不负责读取编码器或 ADC。

主要功能：

- 左右轮独立 PID、速度前馈、低速死区、最大占空比和堵转参数
- PID输出限幅、积分限幅和条件抗积分饱和
- 每个控制周期最多改变 `2%~5%` 的占空比斜坡
- `减速到0 -> 编码器确认停稳 -> 持续稳定一段时间 -> 反向` 状态机
- 两路占空比通过 `TB6612_SetSignedDuties()` 同步提交
- 高占空比且编码器速度接近0的堵转检测
- 欠压、外部过温和外部过流故障输入
- 故障锁存、立即清零输出和进入STBY

速度环通常先使用 PI，即 `Kd=0`。机械噪声和编码器量化会让 D 项放大速度抖动，只有完成 PI 调参并确认确实需要后才加入少量 D。

## 1. 控制结构

```text
左右目标速度
  -> 左右独立前馈 + 死区补偿
  -> 左右独立速度PI（积分限幅 + 抗饱和）
  -> -max_duty~+max_duty限幅
  -> 占空比斜坡与安全换向状态机
  -> 左右同步PWM
  -> TB6612
```

前馈和死区补偿会参与 PID 可用输出范围计算，因此“前馈 + PID”达到 `max_duty` 后，PID 不会继续向饱和方向积累积分。

## 2. 配置

下面参数仅用于接口演示，不能直接作为 MG310 最终参数：

```c
#include "wheel_speed_control.h"

static WheelSpeedControl_Handle wheel_loop;

const WheelSpeedControl_Config wheel_cfg = {
    .driver = &htb6612,
    .wheel = {
        [WHEEL_SPEED_LEFT] = {
            .pid = {
                .kp = 35.0f,
                .ki = 12.0f,
                .kd = 0.0f,
                .output_min = -100.0f,
                .output_max = 100.0f,
                .integrator_min = -35.0f,
                .integrator_max = 35.0f,
                .derivative_filter_tau = 0.02f,
                .derivative_on_measurement = true
            },
            .feedforward_duty_per_mps = 42.0f,
            .minimum_effective_duty = 11.0f,
            .max_duty = 80.0f,
            .ramp_up_percent_per_cycle = 3.0f,
            .ramp_down_percent_per_cycle = 3.0f,
            .stop_speed_threshold_mps = 0.02f,
            .stall_duty_threshold = 60.0f,
            .stall_speed_threshold_mps = 0.01f,
            .stall_timeout_s = 0.50f
        },
        [WHEEL_SPEED_RIGHT] = {
            .pid = {
                .kp = 37.0f,
                .ki = 13.0f,
                .kd = 0.0f,
                .output_min = -100.0f,
                .output_max = 100.0f,
                .integrator_min = -35.0f,
                .integrator_max = 35.0f,
                .derivative_filter_tau = 0.02f,
                .derivative_on_measurement = true
            },
            .feedforward_duty_per_mps = 44.0f,
            .minimum_effective_duty = 12.0f,
            .max_duty = 80.0f,
            .ramp_up_percent_per_cycle = 3.0f,
            .ramp_down_percent_per_cycle = 3.0f,
            .stop_speed_threshold_mps = 0.02f,
            .stall_duty_threshold = 60.0f,
            .stall_speed_threshold_mps = 0.01f,
            .stall_timeout_s = 0.50f
        }
    },
    .target_zero_threshold_mps = 0.005f,
    .reverse_stable_time_s = 0.20f
};

if (!WheelSpeedControl_Init(&wheel_loop, &wheel_cfg)) {
    Error_Handler();
}
if (!WheelSpeedControl_Enable(&wheel_loop)) {
    Error_Handler();
}
```

`ramp_up_percent_per_cycle` 和 `ramp_down_percent_per_cycle` 的有效范围是 `>0~5%`，10ms控制周期建议先用 `3%`。这是每次调用的变化量，因此控制周期必须固定；不能在主循环中以不确定频率调用。

## 3. 10ms控制周期

```c
/* 先更新编码器和滤波速度 */
DualEncoder_Update(&encoder);
SpeedEstimator_Update(&speed,
    DualEncoder_GetDelta(&encoder, ENCODER_LEFT),
    DualEncoder_GetDelta(&encoder, ENCODER_RIGHT),
    0.01f);

/* 电压每50~100ms更新一次，此处使用最近一次状态 */
WheelSpeedControl_SetSafetyInputs(
    &wheel_loop,
    VoltageMonitor_DriveAllowed(&supply_monitor),
    temperature_ok,
    current_ok);

if (!WheelSpeedControl_Update(
        &wheel_loop,
        left_target_mps,
        right_target_mps,
        SpeedEstimator_GetWheelSpeed(&speed, SPEED_ESTIMATOR_LEFT),
        SpeedEstimator_GetWheelSpeed(&speed, SPEED_ESTIMATOR_RIGHT),
        0.01f)) {
    uint32_t faults = WheelSpeedControl_GetFaults(&wheel_loop);
    /* 记录faults并通知整车状态机，不要自动反复清故障 */
}
```

`WheelSpeedControl_Enable()` 内部会唤醒 STBY。STBY 稳定时间未结束时，`WheelSpeedControl_Update()` 只维持0占空比，不会阻塞CPU；稳定时间到达后才开始斜坡输出。

## 4. 安全换向状态机

| 状态 | 行为 |
|---|---|
| `WHEEL_MOTION_STOPPED` | 输出0，等待非零目标 |
| `WHEEL_MOTION_TRACKING` | 按斜坡跟随当前方向的请求占空比 |
| `WHEEL_MOTION_RAMP_TO_ZERO` | 发现目标方向改变，按下降斜坡减到0 |
| `WHEEL_MOTION_WAIT_STOP` | 保持滑行0输出，检查编码器速度是否持续低于阈值 |
| `WHEEL_MOTION_FAULT` | 输出清零、故障锁存并进入STBY |

只有左右轮分别满足 `abs(speed) <= stop_speed_threshold_mps`，并连续保持 `reverse_stable_time_s` 后，对应轮才允许输出反向PWM。仅等待固定毫秒而不检查编码器速度不算可靠停稳。

状态可用于 OLED 或 VOFA 调试：

```c
WheelSpeedControl_MotionState left_state =
    WheelSpeedControl_GetMotionState(&wheel_loop, WHEEL_SPEED_LEFT);
float left_duty =
    WheelSpeedControl_GetAppliedDuty(&wheel_loop, WHEEL_SPEED_LEFT);
```

## 5. 堵转、欠压、过热和过流

堵转判据为：

```text
abs(applied_duty) >= stall_duty_threshold
且 abs(measured_speed) <= stall_speed_threshold_mps
且连续时间 >= stall_timeout_s
```

左右轮分别累计堵转时间，触发 `WHEEL_FAULT_LEFT_STALL` 或 `WHEEL_FAULT_RIGHT_STALL`。启动斜坡和反向等待阶段不会累计堵转时间。

D153B 没有电流采样输出。精确过流检测必须增加低侧采样电阻与电流采样放大器，或使用 INA180、INA181、INA226、ACS712 等电流传感器。没有电流传感器时将 `current_ok` 保持为 `true`，软件仍可利用编码器进行堵转检测，但它不能替代硬件过流保护。

TB6612/D153B 没有提供给 MCU 读取的过温状态引脚。D153B 的板载65℃关断只能作为硬件保护；软件温度监测需要在驱动附近增加 NTC 或数字温度传感器。没有外部温度传感器时将 `temperature_ok` 保持为 `true`，不能声称已经实现软件过热检测。

## 6. 故障恢复

故障不会自动清除：

```c
WheelSpeedControl_SetSafetyInputs(&wheel_loop, true, true, true);
if (WheelSpeedControl_ClearFaults(&wheel_loop)) {
    /* 检查机械和接线后，由用户命令重新使能 */
    WheelSpeedControl_Enable(&wheel_loop);
}
```

清除故障前必须确认电压、温度和电流条件都恢复正常。堵转后应先断开动力并检查车轮、减速箱、接线和负载，不要在程序中自动循环“清故障再启动”。

## 7. 左右轮分别标定

左右 MG310、减速箱、轮胎直径和机械阻力不会完全一致，应分别测量：

1. 左右编码器每轮一圈计数和实际轮周长。
2. 左右轮刚好能够稳定起转的最小占空比。
3. 多个稳态速度点对应的占空比，用于拟合各自前馈系数。
4. 左右轮各自的 `Kp/Ki`，不要复制一套参数后默认两侧一致。
5. 五个目标档位在不同电池电压和地面负载下的误差。

首次闭环调试将车轮架空、把左右 `max_duty` 限制在30%，先确认正向PWM对应正向编码器速度，否则反馈符号错误会导致输出迅速饱和。

## 8. 当前硬件接线与整车测试

本章节记录当前 STM32F407VET6、D153B/TB6612、MG310 编码器电机的实际集成配置。测试时 `APP_TEST_MOTOR_CONTROL` 为 `1`，IMU、OLED 和蓝牙运行路径不参与电机测试。

### 接线

| 信号 | STM32F407VET6 |
|---|---|
| D153B STBY | PC0 |
| D153B AIN1 / AIN2 | PD0 / PD1 |
| D153B PWMA | PC6 / TIM3_CH1 |
| D153B BIN1 / BIN2 | PD2 / PD3 |
| D153B PWMB | PC7 / TIM3_CH2 |
| 编码器组 1 E1A / E1B | PA0 / TIM5_CH1，PA1 / TIM5_CH2 |
| 编码器组 2 A / B | PD12 / TIM4_CH1，PD13 / TIM4_CH2 |
| D153B 电压检测 | PB1 / ADC1_IN9 |
| D153B GND1 | STM32 GND |

电机测试前必须将车轮架空。D153B 的 VM 必须接稳压后的 12 V 电源，不能直接接 6S 电池。编码器 GND 必须与 STM32 GND 共地。

逻辑车轮和 TB6612 物理通道当前映射如下：

| 逻辑轮 | TB6612 物理通道 | 方向极性 |
|---|---|---|
| 左轮 | B: BIN1 / BIN2 / PWMB | `reverse_polarity=true` |
| 右轮 | A: AIN1 / AIN2 / PWMA | `reverse_polarity=true` |

正向车辆指令应使两轮都向车辆前方转动。当前逻辑左轮使用 TIM4（PD12/PD13）并在软件中反向，逻辑右轮使用 TIM5（PA0/PA1）且不反向；物理前进时两侧校正后的总计数都必须为正。

### 编码器参数

速度估算统一使用理论值：

```text
13 线 x 20 减速比 x 4 倍频 = 1040 计数/轮圈
```

左右轮均配置 `counts_per_wheel_revolution = 1040.0f`，轮周长使用 `0.2040 m`。

### 当前 `main.c` 实际参数

本节参数来自当前测试工程，前面的配置代码仅为通用接口示例；整车测试和调试时以本节为准。

| 分类 | 参数 | 当前值 |
|---|---|---:|
| 测试 | 控制周期 | `10 ms` |
| 测试 | 开环编码器检查占空比 | `15%` |
| 测试 | 闭环前进目标/时间 | `+0.30 m/s`，`6 s` |
| 测试 | 闭环后退目标/时间 | `-0.25 m/s`，`6 s` |
| 测试 | 最终停止时间 | `3 s` |
| 速度估算 | 左右每圈计数 | `1040.0` |
| 速度估算 | 左右轮周长 | `0.2040 m` |
| 速度估算 | 低通截止频率 | `12.0 Hz` |
| 速度估算 | 最大有效速度 | `3.0 m/s` |
| PI | `Kp` | `220.0` |
| PI | `Ki` | `75.0` |
| PI | `Kd` | `0.0` |
| PI | 输出范围 | `-25.0 ~ +25.0%` |
| PI | 积分范围 | `-12.0 ~ +12.0` |
| PI | 微分滤波时间常数 | `0.02 s` |
| 轮速控制 | 前馈系数 | `30.0 %/(m/s)` |
| 轮速控制 | 最小有效占空比 | `10.0%` |
| 轮速控制 | 最大占空比 | `25.0%` |
| 轮速控制 | 上升斜坡 | `0.08%/10 ms` |
| 轮速控制 | 下降斜坡 | `3.0%/10 ms` |
| 轮速控制 | 停止速度阈值 | `0.03 m/s` |
| 轮速控制 | 目标零速阈值 | `0.005 m/s` |
| 轮速控制 | 反向前停稳时间 | `0.20 s` |
| 堵转检测 | 占空比阈值 | `23.0%` |
| 堵转检测 | 速度阈值 | `0.01 m/s` |
| 堵转检测 | 持续时间 | `1.0 s` |
| 电压检测 | VDDA / 分压 | `3.30 V`，`10 kOhm / 1 kOhm` |
| 电压检测 | 滤波系数 | `0.15` |
| 电压检测 | 警告/严重欠压 | `10.8 V / 10.0 V` |
| 电压检测 | 过压/回差 | `13.5 V / 0.3 V` |
| 电压检测 | ADC 超时 | `2 ms` |

### 正常测试顺序

1. 12 V 母线有效并稳定 500 ms 后，程序继续运行。
2. 复位后至少等待 3 秒。
3. 两个逻辑轮以 15% 占空比前转 1.5 秒。
4. 两侧校正后的编码器总数必须为正且至少为 20。
5. 驱动进入待机 1 秒并复位速度/编码器状态。
6. 闭环以 `+0.30 m/s` 运行 6 秒，最大占空比为 25%。
7. 目标改为 `-0.25 m/s`，验证减速到零、确认停止后再安全反转，持续 6 秒。
8. 请求零速度 3 秒后，驱动永久进入待机。

正常完成条件为：`motor_test_stage=7`、`motor_test_completed=true`、`motor_test_faults=0`、`motor_test_wheel_faults=0`，且 STBY 为低。

故障位：驱动 `0x01`、左编码器 `0x02`、右编码器 `0x04`、速度估算 `0x08`、供电 `0x10`、轮速控制 `0x20`。任一故障都会清零 PWM 并进入待机；堵转故障不能由程序自动循环清除。

### 调试变量和编码器诊断

监视 `motor_test_stage`、`motor_test_faults`、`motor_test_voltage`、`motor_test_left_total`、`motor_test_right_total`、左右实测/目标速度、左右占空比、左右运动状态，以及 `motor_test_wheel_faults`。

编码器诊断变量：

| 变量 | 含义 | 正常现象 |
|---|---|---|
| `motor_test_left_timer_count` | 逻辑左侧 TIM4 原始计数 | 左轮转动时持续变化 |
| `motor_test_right_timer_count` | 逻辑右侧 TIM5 原始计数 | 右轮转动时持续变化 |
| `motor_test_left_encoder_a/b` | 逻辑左侧 PD12/PD13 电平 | 左轮转动时均在 0/1 间变化 |
| `motor_test_right_encoder_a/b` | 逻辑右侧 PA0/PA1 电平 | 右轮转动时均在 0/1 间变化 |

电机转动时，如果总计数只在 `-1`、`0`、`+1` 附近变化，表示 MCU 只收到了噪声或偶发边沿，而没有收到有效的 A/B 正交脉冲。应检查编码器 VCC、GND、A/B 信号线以及连接器。A/B 必须接编码器信号输出，不能接 TB6612 的电机输出端。

如果编码器是开漏输出，A、B 各使用一个 `4.7kΩ 至 10kΩ` 电阻上拉到 3.3 V；不能上拉到未经确认的编码器供电电压。

### 手动编码器检查

当前正常固件关闭了手动标定：`APP_ENCODER_CALIBRATION_MODE=0`。需要手动检查时，将标定模式和手动模式均设为 `1`，TB6612 会保持待机、不会输出 PWM。手动转选定轮子 10 圈后读取对应累计值，并计算：

```text
counts_per_wheel_revolution = abs(total) / 10
```
