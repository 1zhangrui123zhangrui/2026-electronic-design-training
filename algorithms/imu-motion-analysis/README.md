# 姿态与运动分析模块

本模块接收ICM-42688校准后的六轴样本，完成分层信号滤波、Mahony四元数姿态、Roll/Pitch/Yaw、倾倒、振动、静止状态、外部绝对航向修正和算法健康监测。

## 文件

- `imu_signal_filter.c/.h`：3点中值、二阶Butterworth低通和Notch。
- `imu_motion_analysis.c/.h`：四元数姿态、外部航向、运动分析和健康状态。
- `README.md`：参数、调用和测试说明。

需要同时加入ICM驱动的 `icm42688.c/.h`。数学函数需要链接 `-lm`。

## 坐标与姿态

输入必须已经映射到车体坐标：

```text
X：车头向前
Y：车体向左
Z：车体向上
```

四元数同时积分GX/GY/GZ，每次更新后归一化，并转换为：

```text
Roll  ：绕X轴
Pitch ：绕Y轴
Yaw   ：绕Z轴，范围[-180, 180)
```

加速度计只观测重力方向，因此能够长期修正Roll/Pitch，不能独立修正Yaw。

## 分层滤波

默认姿态滤波链：

```text
ICM内部AAF和UI低通
        ↓
3点中值滤波
        ↓
二阶Butterworth低通
        ↓
可选Notch陷波
        ↓
Mahony姿态更新
```

默认设置：

```c
config.filter.sample_rate_hz = 200.0f;
config.filter.median_enabled = true;
config.filter.lowpass_enabled = true;
config.filter.lowpass_cutoff_hz = 20.0f;
config.filter.notch_enabled = false;
```

普通姿态可从10～30 Hz低通开始；快速运动可提高到50～100 Hz，但截止频率必须低于Nyquist频率。滤波越重，延迟越大。

Notch只用于VOFA频谱或实验确认的固定机械频率：

```c
config.filter.notch_enabled = true;
config.filter.notch_frequency_hz = 50.0f;
config.filter.notch_q = 5.0f;
```

不要因为看到噪声就随意开启50 Hz陷波。电机振动频率会随转速变化时，固定Notch效果有限。

姿态使用完整滤波结果；振动强度使用原始校准加速度的高通残差，避免姿态低通把需要检测的振动一起滤掉。

## 初始化

```c
#include "imu_motion_analysis.h"

static IMU_MotionHandle motion;

static void App_MotionInit(void)
{
    IMU_MotionConfig config;
    IMU_MotionDefaultConfig(&config);

    /* 必须与ICM的200 Hz ODR一致 */
    config.filter.sample_rate_hz = 200.0f;
    config.filter.lowpass_cutoff_hz = 20.0f;

    config.tilt_enter_deg = 35.0f;
    config.tilt_exit_deg = 28.0f;
    config.tilt_hold_ms = 200U;

    if (IMU_MotionInit(&motion, &config) != IMU_MOTION_OK) {
        Error_Handler();
    }
}
```

## 推荐主循环

直接使用ICM样本中的真实 `dt_s`：

```c
ICM42688_Data sample;

while (1)
{
    ICM42688_Status status = ICM42688_ReadIfReady(&imu, &sample);

    if (status == ICM42688_OK) {
        IMU_MotionStatus motion_status =
            IMU_MotionUpdateSample(&motion, &sample);

        if (motion_status == IMU_MOTION_OK) {
            const IMU_MotionState *state =
                IMU_MotionGetState(&motion);
            const IMU_MotionHealth *health =
                IMU_MotionGetHealth(&motion);

            float roll = state->roll_deg;
            float pitch = state->pitch_deg;
            float yaw = state->yaw_deg;
            float confidence = health->confidence;
        }
    }

    (void)ICM42688_Process(&imu, HAL_GetTick());
}
```

不要在EXTI回调中执行滤波、姿态、VOFA或OLED操作。

## 加速度动态权重

当加速度模长接近1 g时，Mahony使用加速度方向修正Roll/Pitch。当发生剧烈线性加速度、碰撞或振动时：

- `accel_correction_weight`从1逐渐降低。
- 超出可信范围时降为0。
- 暂时只使用陀螺积分。
- `health.accel_trusted=false`。

这避免把运动加速度误认为重力。加速度恢复正常后修正会自动恢复。

## 外部绝对航向

统一接口支持：

```text
MAGNETOMETER
DUAL_GNSS
VISION
UWB
ENCODER_MODEL
OPTICAL
```

例如外部定位输出航向：

```c
IMU_MotionSetExternalHeading(&motion,
                             IMU_HEADING_VISION,
                             vision_yaw_deg,
                             vision_accuracy_deg,
                             vision_disturbed,
                             HAL_GetTick());
```

模块检查：

- 数据是否超时。
- 精度是否低于允许上限。
- 是否被标记为受干扰。
- 航向误差是否需要限速修正。

有效航向以世界Z轴小角度渐进修正四元数，不直接跳变Yaw。默认最大修正速度30 dps。

磁力计输入必须先完成硬铁、软铁和安装角校准，并在电机不同工况下做干扰检测。未经标定的磁力计可能比纯陀螺结果更差。编码器运动学只能在轮胎不打滑且车辆运动时约束部分漂移，不是绝对航向传感器。

## 偏航限制

没有外部航向时，Yaw来自完整三轴四元数积分，比直接积分机体GZ适用于更一般的三维运动，但仍会随陀螺零偏长期漂移。

```c
float yaw = IMU_MotionGetYaw(&motion);
```

短时间直线控制可使用该Yaw；长期航向必须接入可观测航向来源。

## 倾倒检测

默认规则：

1. Roll或Pitch绝对值达到35°。
2. 连续保持200 ms后置 `tilted=true`。
3. 恢复到28°以内才解除。

```c
if (IMU_MotionIsTilted(&motion)) {
    /* 由整车状态机停止电机 */
}
```

模块只给出状态，不直接操作TB6612。

## 振动强度

输出：

```text
vibration_instant_g
vibration_rms_g
QUIET / LIGHT / MEDIUM / STRONG
```

默认等级：

| 等级 | RMS范围 |
|---|---|
| QUIET | `<0.03 g` |
| LIGHT | `0.03~0.08 g` |
| MEDIUM | `0.08~0.15 g` |
| STRONG | `>=0.15 g` |

阈值必须根据实际底盘、电机转速和固定方式通过VOFA重新确定。

## 静止状态

使用 `IMU_MotionUpdateSample()`时，最终静止状态来自ICM驱动的300 ms均值/方差窗口，而不是姿态层的单点阈值。只有连续窗口确认静止后，驱动才允许在线零偏学习。

```c
if (IMU_MotionIsStationary(&motion)) {
    /* 仍建议同时检查左右编码器速度接近0 */
}
```

直接调用通用 `IMU_MotionUpdate()`而不传ICM样本时，会退化为角速度、加速度模长、振动和保持时间判断。

## 健康监测

```c
const IMU_MotionHealth *health = IMU_MotionGetHealth(&motion);
```

提供：

```text
stationary
accel_trusted
external_heading_valid
external_heading_disturbed
sample_dropped
dt_abnormal
gyro_saturated
calibration_valid
calibration_flags
temperature_compensated
bias_tracking_active
applied_gyro_bias_dps[3]
filter_active
confidence
yaw_confidence
dropped_samples_total
dt_anomaly_count
gyro_saturation_count
external_heading_reject_count
```

置信度会在加速度不可信、dt异常、漏样、陀螺饱和或未标定时下降。没有有效外部航向时，`yaw_confidence`低于Roll/Pitch总体置信度。

应用建议：

- `gyro_saturated=true`：当前姿态增量可能丢失，考虑提高陀螺量程。
- 持续 `sample_dropped=true`：提高任务频率或改用FIFO。
- 持续 `dt_abnormal=true`：检查TIM2、ODR和任务调度。
- `accel_trusted=false`：暂时不要依赖加速度修正后的瞬时姿态。
- `external_heading_disturbed=true`：停止融合该航向源并报警。
- `confidence`过低：进入降级控制或安全状态。

## 事件回调

```c
static void App_MotionEvent(IMU_MotionHandle *handle,
                            IMU_MotionEvent event,
                            void *context)
{
    (void)handle;
    (void)context;

    if (event == IMU_MOTION_EVENT_HEALTH_CHANGED) {
        imu_health_changed = true;
    }
}

IMU_MotionSetEventCallback(&motion, App_MotionEvent, NULL);
```

回调中只设置标志，不执行阻塞通信。

## VOFA通道

建议至少观察：

```text
filtered_accel_x
filtered_accel_y
filtered_accel_z
filtered_gyro_x
filtered_gyro_y
filtered_gyro_z
roll
pitch
yaw
vibration_rms
accel_correction_weight
confidence
yaw_confidence
dropped_samples
dt_s
```

先在静止、电机关闭、电机不同档位和实际运动状态下分别记录数据，再调整滤波截止频率、Notch、振动阈值和Mahony参数。
