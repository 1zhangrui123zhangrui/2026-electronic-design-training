# PID控制器

通用离散PID，包含输出限幅、积分限幅、条件抗积分饱和、微分一阶低通和“对测量微分”选项。速度环建议对测量微分，方向环使用包装后的角度误差并调用 `PID_UpdateError()`。

本模块不使用外设，无需CubeMX配置。调用周期必须稳定，`dt_s`单位是秒。

```c
PID_Handle speed_pid;
const PID_Config cfg = {
    .kp = 40.0f, .ki = 15.0f, .kd = 0.2f,
    .output_min = -100.0f, .output_max = 100.0f,
    .integrator_min = -40.0f, .integrator_max = 40.0f,
    .derivative_filter_tau = 0.02f,
    .derivative_on_measurement = true
};
PID_Init(&speed_pid, &cfg);

/* 每10ms */
float pwm = PID_Update(&speed_pid, target_mps, measured_mps, 0.01f);
```

调参顺序建议先令 `Ki=Kd=0` 增大Kp，再逐渐加入Ki消除稳态误差，最后按需加入少量Kd。目标速度切换、停车或故障清除时调用 `PID_Reset()`，否则旧积分可能造成突然冲击。README中的参数仅是接口示例，不能直接当作MG310最终参数。
