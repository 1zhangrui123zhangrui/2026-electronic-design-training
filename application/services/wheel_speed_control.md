# 左右轮速度闭环

模块包含左右两个独立PID，将方向环给出的左右目标线速度转换成 `-100~100%` 的TB6612带符号占空比。支持速度前馈、最小有效占空比、输出限制和停车积分清零。

```c
WheelSpeedControl_Config cfg = {
    .driver = &htb6612,
    .left_pid = left_pid_cfg,
    .right_pid = right_pid_cfg,
    .feedforward_duty_per_mps = 45.0f,
    .minimum_effective_duty = 12.0f,
    .stop_speed_threshold_mps = 0.01f,
    .max_duty = 85.0f
};
WheelSpeedControl_Init(&wheel_loop, &cfg);
WheelSpeedControl_Enable(&wheel_loop);

/* 每10ms */
WheelSpeedControl_Update(&wheel_loop, left_target, right_target,
                         speed.left_speed_mps, speed.right_speed_mps, 0.01f);
```

初始化前TB6612必须已经初始化并唤醒。停车或故障调用 `WheelSpeedControl_Disable()`。首次调试将车轮架空、把 `max_duty`限制在30%，先确认左右反馈符号正确：正向PWM必须得到正速度，否则闭环会立即满输出。

本模块不增加CubeMX外设，依赖TB6612、编码器测速和PID模块。要满足5%误差，应分别标定左右轮参数，固定10ms周期，并在电池不同电压下测试；不要只调一档速度。
