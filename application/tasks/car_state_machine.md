# 整车状态机

状态机管理待机、就绪、前进、后退、换向刹车和故障，保存五档目标速度。它不直接操作硬件，上层根据状态调用TB6612和控制环。

```c
const CarState_Config cfg = {
    .speed_level_mps = {0.20f, 0.35f, 0.50f, 0.65f, 0.80f},
    .reversal_brake_ms = 300U
};
CarState_Init(&car, &cfg);
CarState_SetSpeedLevel(&car, 1U);
CarState_Enable(&car);

CarState_CommandForward(&car, HAL_GetTick());
CarState_Update(&car, HAL_GetTick());
float target = CarState_GetTargetSpeed(&car);
```

从前进直接命令后退时，状态机会先输出0目标并保持 `BRAKING` 指定时间，再进入后退。`CarState_ShouldBrake()`为true时可调用TB6612短刹车；故障时还应进入硬件待机。

本模块没有独立CubeMX配置，时间来自1ms `HAL_GetTick()`。五档速度必须严格递增，实际值应低于底盘能稳定达到的最高速度。欠压、IMU失败或驱动错误通过 `CarState_SetFault()`锁定，排除故障后调用 `CarState_ClearFault()`，随后必须重新Enable。
