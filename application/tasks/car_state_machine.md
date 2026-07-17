# 整车状态机

状态机管理待机、就绪、前进、后退、停止过渡和故障，并保存五档目标速度。它只生成目标速度，不直接操作 TB6612。

```c
const CarState_Config cfg = {
    .speed_level_mps = {0.20f, 0.35f, 0.50f, 0.65f, 0.80f},
    .minimum_zero_target_ms = 300U
};

CarState_Init(&car, &cfg);
CarState_SetSpeedLevel(&car, 1U);
CarState_Enable(&car);

CarState_CommandForward(&car, HAL_GetTick());
CarState_Update(&car, HAL_GetTick());
float target = CarState_GetTargetSpeed(&car);
```

从前进命令切换为后退时，本层先输出0目标并至少保持 `minimum_zero_target_ms`，然后才允许生成反向目标。该时间只是上层命令的最短零速过渡，不代表电机已经机械停稳。

实际输出必须继续交给“左右轮速度闭环”模块。该模块会把占空比斜坡降到0，检查左右编码器速度持续低于阈值后才允许反向。启用速度闭环时，禁止根据 `CAR_STATE_BRAKING` 直接调用 `TB6612_Brake()` 或直接输出反向PWM，否则会绕过安全换向状态机。

```c
CarState_Update(&car, HAL_GetTick());
float target = CarState_GetTargetSpeed(&car);

WheelSpeedControl_Update(
    &wheel_loop,
    target,
    target,
    left_measured_mps,
    right_measured_mps,
    0.01f);
```

`CarState_IsStopping()` 只用于 UI、日志或上层流程判断，不表示应立即短刹车。紧急故障由速度闭环锁存、清零PWM并进入STBY；排除故障后必须显式清除并重新使能。

本模块没有独立 CubeMX 配置，时间来自1ms `HAL_GetTick()`。五档速度必须严格递增，实际值应低于底盘能够稳定达到的最高速度。
