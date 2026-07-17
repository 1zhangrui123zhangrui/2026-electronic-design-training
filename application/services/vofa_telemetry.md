# VOFA数据发送

通过HC-05向电脑虚拟串口发送小车遥测，支持VOFA+的FireWater文本协议和JustFloat二进制协议。默认10个通道顺序如下：

1. 目标小车速度
2. 当前小车速度
3. 左轮速度
4. 右轮速度
5. 目标偏航角
6. 当前偏航角
7. 电池电压
8. 左PWM占空比
9. 右PWM占空比
10. 整车状态枚举值

## VOFA配置

1. Windows蓝牙设置中配对HC-05，密码通常为 `1234` 或 `0000`。
2. 在设备管理器确认HC-05的“传出”虚拟COM口。
3. VOFA+中新建串口，波特率选HC-05串口侧波特率，例如9600，格式8N1。
4. 代码选择FireWater时，VOFA协议选择FireWater；选择JustFloat时，VOFA协议选择JustFloat。
5. 添加曲线并绑定对应通道。考核波形至少显示目标速度和当前小车速度。

```c
VOFA_Init(&vofa, &hc05, VOFA_PROTOCOL_FIREWATER, 30U);

VOFA_Frame frame = {
    .target_speed_mps = target,
    .car_speed_mps = SpeedEstimator_GetCarSpeed(&speed),
    .left_speed_mps = SpeedEstimator_GetWheelSpeed(
        &speed, SPEED_ESTIMATOR_LEFT),
    .right_speed_mps = SpeedEstimator_GetWheelSpeed(
        &speed, SPEED_ESTIMATOR_RIGHT),
    .target_yaw_deg = heading.target_yaw_deg,
    .current_yaw_deg = yaw.yaw_deg,
    .battery_voltage = battery.voltage,
    .left_duty_percent = wheel_loop.left_output_duty,
    .right_duty_percent = wheel_loop.right_output_duty,
    .car_state = (float)car.state
};
VOFA_SendFrame(&vofa, &frame); /* 每20~50ms */
```

FireWater方便肉眼查看，但使用浮点 `snprintf` 时STM32CubeIDE需要在链接选项启用 `Use float with printf`（等价于 `-u _printf_float`），且代码体积较大。JustFloat更省带宽，不需要浮点格式化。9600波特率下建议优先JustFloat或降低到20Hz；若使用FireWater 10通道，建议将HC-05波特率配置为115200。

本模块复用HC-05的CubeMX串口配置，不增加外设。遥测失败不应阻塞速度控制或立即停车，使用 `failed_frames`统计链路质量。
