# Layer Mapping

匀速直线小车各模块的具体落点、控制数据流和 CubeMX 外设分配见 [car-control-system.md](car-control-system.md)。

本文件给出架构图和当前仓库目录之间的一一映射关系。

## 应用层

- 对应目录: `application/tasks/`, `application/services/`
- 主要职责: 任务编排、流程控制、模块协同

## 运算与基础逻辑层

- 对应目录: `algorithms/pid/`, `algorithms/kalman/`, `algorithms/data_pipeline/`
- 主要职责: 控制算法、滤波、数据处理

## 驱动层

- 对应目录: `drivers/imu/`, `drivers/motor/`, `drivers/oled/`
- 主要职责: 设备驱动封装

## 操作系统层

- 对应目录: `os/freertos/`
- 主要职责: RTOS 相关能力

## 硬件抽象层

- 对应目录: `hal/cmsis/`, `hal/hal_driver/`, `hal/startup/`, `hal/linker/`
- 主要职责: 启动、CMSIS、HAL 适配、链接脚本

## 硬件层

- 对应目录: `hardware/board/`, `hardware/interfaces/`
- 主要职责: 板级初始化、引脚映射、接口说明

## 工程入口层

- CubeMX 生成入口: `projects/cubemx/competition_board_v1/`
- CLion 工程入口: `projects/clion/`

## 附加约束

- CubeMX 生成代码不作为长期业务代码主存放区
- 第三方库源码统一收口到 `third_party/`
- 不保留当前不用的 IDE 工程入口目录
