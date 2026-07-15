# 车速计算和滤波

模块将左右编码器周期增量换算为轮速和小车线速度，并进行一阶低通滤波。小车速度定义为左右轮线速度平均值：

```text
car_speed = (left_speed + right_speed) / 2
```

该值才是发送给VOFA和计算五档误差的“小车速度”，不是电机转速。

## 参数确定

`counts_per_wheel_revolution` 是车轮转一整圈时定时器累计的计数，通常为：

```text
编码器单通道每电机圈脉冲数 * 4倍频 * 减速比
```

不同MG310编码器版本参数不同，应在车轮上做标记，手转10圈读取累计计数，再除以10实测。轮周长也应让小车直线滚动多圈后用实际距离标定。

```c
SpeedEstimator_Handle speed;
const SpeedEstimator_Config cfg = {
    .counts_per_wheel_revolution = 1560.0f, /* 示例，必须实测 */
    .wheel_circumference_m = 0.2042f,
    .low_pass_cutoff_hz = 12.0f,
    .max_valid_speed_mps = 3.0f
};
SpeedEstimator_Init(&speed, &cfg);

/* 与编码器读取同周期，例如10ms */
DualEncoder_Update(&encoder);
SpeedEstimator_Update(&speed,
    DualEncoder_GetDelta(&encoder, ENCODER_LEFT),
    DualEncoder_GetDelta(&encoder, ENCODER_RIGHT), 0.01f);
```

本模块不需要额外CubeMX配置，依赖“两个编码器定时器均设置Period=65535”。截止频率越低波形越稳，但控制延迟越大，速度环初调建议10~20Hz。
