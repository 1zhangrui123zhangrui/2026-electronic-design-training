# 直线方向闭环

开始运动时锁定当前偏航角。方向PID根据最短偏航误差生成速度修正量，再分配左右轮目标：

```text
left_target  = base_speed - correction
right_target = base_speed + correction
```

```c
HeadingControl_Start(&heading, yaw.yaw_deg); /* 每次开始一段直线只调用一次 */
HeadingControl_Update(&heading, target_speed, yaw.yaw_deg, 0.01f,
                      &left_target, &right_target);
```

配置中的PID输出单位是 `m/s`，所以方向环输出范围通常限制在基础速度的20%~40%。示例初始参数可从 `Kp=0.005~0.02 m/s/deg、Ki=0、Kd=0` 开始，实际符号取决于IMU安装方向和左右轮定义。若偏航后修正方向相反，应先修正IMU Z轴符号或左右轮映射，不要用错误符号继续调PID。

本模块没有额外CubeMX配置，依赖PID模块和角度环绕模块。进入停车、待机和故障状态时调用 `HeadingControl_Stop()`；重新前进或后退时重新锁定当前角度。
