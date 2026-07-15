# 匀速直线小车控制系统

本文描述 STM32F407VET6 模块测试阶段的整车控制代码。目标硬件包括 MG310 编码器电机、TB6612FNG、ICM-42688、HC-05 和 6S 锂电池供电系统。

当前代码已通过 STM32F4 HAL 头文件环境下的严格语法编译检查，但尚未完成实车联调。编码器每圈计数、轮径、PID 参数、IMU 安装方向、电池阈值和具体 GPIO 均需要结合实际硬件标定。

## 分层结构

```mermaid
flowchart TB
    APP["application<br/>状态机、闭环协调、命令和遥测"]
    ALG["algorithms<br/>PID、速度换算、偏航解算、角度和协议"]
    DRV["drivers<br/>TB6612、编码器、ICM-42688、HC-05、按键和电压"]
    HAL["STM32F4 HAL / CubeMX<br/>GPIO、TIM、SPI、UART、ADC"]
    HW["小车硬件"]
    APP --> ALG --> DRV --> HAL --> HW
```

## 模块落点

| 层级 | 文件 | 职责 |
|---|---|---|
| drivers | `drivers/motor/tb6612.c` | 双路方向、PWM、刹车和待机 |
| drivers | `drivers/encoder/dual_encoder.c` | 两路定时器编码器计数 |
| drivers | `drivers/imu/icm42688.c` | IMU SPI 寄存器、采样和标定 |
| drivers | `drivers/hc05/hc05.c` | 蓝牙串口中断接收与发送 |
| drivers | `drivers/key/key_scan.c` | 非阻塞按键消抖和事件 |
| drivers | `drivers/power/voltage_monitor.c` | 电池 ADC 换算和阈值保护 |
| algorithms | `algorithms/pid/pid_controller.c` | 通用 PID |
| algorithms | `algorithms/data_pipeline/speed_estimator.c` | 编码器增量到小车速度 |
| algorithms | `algorithms/data_pipeline/angle_math.c` | 偏航角环绕和最短误差 |
| algorithms | `algorithms/data_pipeline/bluetooth_protocol.c` | 蓝牙文本协议解析 |
| algorithms | `algorithms/attitude/yaw_estimator.c` | 陀螺仪 Z 轴偏航积分 |
| application | `application/tasks/car_state_machine.c` | 五档、前后运动和故障状态 |
| application | `application/services/heading_control.c` | 偏航角直线闭环 |
| application | `application/services/wheel_speed_control.c` | 左右轮速度闭环 |
| application | `application/services/command_input.c` | 按键与无线命令统一入口 |
| application | `application/services/vofa_telemetry.c` | VOFA 小车速度和状态遥测 |
| tests | `tests/five_speed_test.c` | 五档稳态误差统计和 5% 判定 |

各模块旁的 `README.md` 或同名 `.md` 文件包含独立的 CubeMX 配置、接线、初始化和调用示例。

## 控制数据流

```mermaid
flowchart LR
    ENC["编码器计数"] --> SPEED["左右轮与小车速度"]
    IMU["Z 轴角速度"] --> YAW["偏航角"]
    CMD["五档目标速度"] --> HEAD["方向 PID"]
    YAW --> HEAD
    HEAD --> TARGET["左右轮目标速度"]
    TARGET --> WHEEL["双轮速度 PID"]
    SPEED --> WHEEL
    WHEEL --> MOTOR["TB6612 PWM"]
    SPEED --> VOFA["VOFA 波形"]
```

小车速度定义为左右轮线速度平均值，而不是单个电机速度：

```text
car_speed = (left_speed + right_speed) / 2
```

方向环锁定开始直线运动时的偏航角，并产生左右目标速度差；两个速度内环分别根据编码器反馈控制左右 PWM。

## CubeMX 外设

| 外设 | 用途 | 关键设置 |
|---|---|---|
| TIM3 CH1/CH2 | TB6612 PWMA/PWMB | 20 kHz PWM |
| TIM2 Encoder | 左编码器 | Encoder TI1+TI2，Period 65535 |
| TIM4 Encoder | 右编码器 | Encoder TI1+TI2，Period 65535 |
| SPI1 | ICM-42688 | Master，Mode 0，8-bit，低于 24 MHz |
| USART2 | HC-05 | 8N1，开启接收中断 |
| ADC1 | 6S 电池分压 | 12-bit，长采样周期，软件触发 |
| SysTick | 软件调度 | HAL 默认 1 ms 节拍 |

推荐任务周期：按键和命令 1 至 5 ms，编码器、IMU 和双闭环 10 ms，VOFA 20 至 50 ms，电池检测 100 ms。控制链路中不应使用长时间 `HAL_Delay()`。

## 电源边界

6S 锂电池满电为 25.2 V，不能直接连接 TB6612FNG。必须先降压到 MG310 额定电压，并确认降压模块与 TB6612 的持续电流、启动电流和堵转电流能力。软件欠压保护不能替代 BMS、保险丝和硬件断电保护。
