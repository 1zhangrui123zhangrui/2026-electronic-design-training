# IMU偏航角解算

使用ICM-42688的Z轴角速度积分得到偏航角，输出 `[-180,180)` 包装角和连续累计角。车辆静止时可缓慢学习驱动层标定后剩余的零偏。

```c
YawEstimator_Handle yaw;
const YawEstimator_Config cfg = {
    .gyro_deadband_dps = 0.05f,
    .stationary_threshold_dps = 1.0f,
    .bias_adaptation_rate = 0.002f,
    .max_dt_s = 0.03f
};
YawEstimator_Init(&yaw, &cfg);

/* 每10ms，sample来自ICM42688_Read */
bool stationary = fabsf(SpeedEstimator_GetCarSpeed(&speed)) < 0.01f;
YawEstimator_Update(&yaw, sample.gyro_dps[2], stationary, 0.01f);
```

本模块无额外CubeMX配置，但控制周期必须稳定，不能用不准确的循环延时作为 `dt_s`。启动时先让车静止执行 `ICM42688_CalibrateGyro()`，再重置偏航角并锁定直线目标角。

ICM-42688是六轴IMU，没有磁力计，偏航角没有绝对参考，长时间必然漂移。本方案适用于考核中的短时间直线控制；如果运行时间很长，应加入编码器航向约束或磁力计融合。
