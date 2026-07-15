# 偏航角环绕处理

提供角度包装、最短角误差和连续角展开，解决 `179°` 与 `-179°` 实际只差2°却被直接相减成358°的问题。

```c
float error = Angle_ShortestError(target_yaw, current_yaw);
/* target=179, current=-179，结果为-2度 */
```

本模块无CubeMX配置。编译时需要链接数学库；STM32CubeIDE通常已加入 `-lm`。方向PID必须使用 `Angle_ShortestError()` 的结果，不允许直接执行 `target-current`。包装范围分别是 `[-180,180)` 和 `[0,360)`。
