# 车速计算和滤波

本模块将左右编码器周期增量分别换算为左右轮线速度，并使用一阶低通滤波。左右轮拥有独立的每圈计数和轮周长标定参数，小车速度定义为：

```text
car_speed = (left_speed + right_speed) / 2
```

该值才是发送给 VOFA 和计算五档误差的“小车速度”，不是电机轴转速，也不是单个车轮速度。

## 1. 左右轮独立标定

每个轮子的 `counts_per_wheel_revolution` 是车轮转一整圈时定时器累计的计数，理论值通常为：

```text
编码器单通道每电机圈脉冲数 * 4倍频 * 减速比
```

不同 MG310 编码器和减速比版本可能不同，左右减速箱也可能存在误差。建议分别在两个轮胎上做标记，每侧手转10圈，读取累计计数后除以10。左右轮周长也应分别让轮胎滚动多圈后测量实际距离，不要只使用标称直径计算。

## 2. 初始化

```c
SpeedEstimator_Handle speed;

const SpeedEstimator_Config speed_cfg = {
    .wheel = {
        [SPEED_ESTIMATOR_LEFT] = {
            .counts_per_wheel_revolution = 1562.0f,
            .wheel_circumference_m = 0.2040f
        },
        [SPEED_ESTIMATOR_RIGHT] = {
            .counts_per_wheel_revolution = 1558.0f,
            .wheel_circumference_m = 0.2035f
        }
    },
    .low_pass_cutoff_hz = 12.0f,
    .max_valid_speed_mps = 3.0f
};

if (!SpeedEstimator_Init(&speed, &speed_cfg)) {
    Error_Handler();
}
```

示例数值必须替换为实测结果。

## 3. 固定周期更新

```c
/* 与编码器读取同周期，例如每10ms */
DualEncoder_Update(&encoder);
if (!SpeedEstimator_Update(
        &speed,
        DualEncoder_GetDelta(&encoder, ENCODER_LEFT),
        DualEncoder_GetDelta(&encoder, ENCODER_RIGHT),
        0.01f)) {
    /* dt异常或速度超过max_valid_speed_mps，进入传感器故障处理 */
}

float left_speed = SpeedEstimator_GetWheelSpeed(
    &speed, SPEED_ESTIMATOR_LEFT);
float right_speed = SpeedEstimator_GetWheelSpeed(
    &speed, SPEED_ESTIMATOR_RIGHT);
float car_speed = SpeedEstimator_GetCarSpeed(&speed);
```

`max_valid_speed_mps` 用于拒绝编码器跳变产生的不合理速度。被拒绝的样本不会更新滤波速度和累计距离。

## 4. 低通滤波

滤波器为一阶低通，系数根据真实 `dt_s` 和截止频率实时计算。截止频率越低，速度波形越稳，但控制延迟越大。10ms速度环初调建议从 `10~20Hz` 开始，再根据编码器分辨率和机械噪声调整。

设置 `low_pass_cutoff_hz = 0` 可以关闭滤波。闭环控制使用滤波速度，VOFA 调试时可以同时发送以下值：

```c
float left_raw = SpeedEstimator_GetWheelRawSpeed(
    &speed, SPEED_ESTIMATOR_LEFT);
float left_filtered = SpeedEstimator_GetWheelSpeed(
    &speed, SPEED_ESTIMATOR_LEFT);
```

如果滤波值明显落后于实际运动，应提高截止频率，而不是盲目增大 PID 参数。

本模块不需要额外 CubeMX 配置，依赖“两路编码器计数”模块。两个编码器定时器均应设置 `Period=65535`，并在固定控制周期读取。
