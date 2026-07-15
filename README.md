# 电赛控制仓库规范

本仓库用于电赛控制类项目开发，默认工作流为：

`GitHub + CubeMX + CLion`

这份 `README` 不是介绍性文档，而是仓库的执行规范。以后新增代码、重构代码、接入新模块时，默认先按这里的规则放置文件，除非有充分理由，否则不要随意打破。

## 目标

本仓库同时追求两件事：

1. 分层清楚，后期不会因为赶比赛把代码堆成一团。
2. 目录不过度嵌套，开发时能快速找到代码和放置新文件。

## 当前目录结构

```text
application/
  tasks/
  services/
algorithms/
  pid/
  kalman/
  data_pipeline/
drivers/
  imu/
  motor/
  oled/
os/
  freertos/
hal/
  cmsis/
  hal_driver/
  startup/
  linker/
hardware/
  board/
  interfaces/
projects/
  cubemx/
    competition_board_v1/
  clion/
docs/
scripts/
tests/
third_party/
  u8g2/
output/
```

## 每一层写什么代码

### `application/`

这里放系统任务和应用编排代码，负责“系统要做什么”和“多个模块怎么配合”。

应放内容：

- 控制主流程
- 任务状态机
- 比赛运行逻辑
- 模块协同逻辑
- 显示任务、控制任务、通信任务的调度关系

不应放内容：

- 寄存器操作
- HAL 细节
- 具体传感器驱动细节
- 可复用的纯算法实现

新增文件放置规则：

- 新增“任务入口”放到 `application/tasks/`
- 新增“系统服务/模块协调器”放到 `application/services/`

### `algorithms/`

这里放和具体硬件弱相关、可复用的算法代码。

应放内容：

- PID 控制
- 卡尔曼滤波
- 数据融合
- 编码器速度计算中的纯数学部分
- 数据打包、解包、转换

不应放内容：

- GPIO、I2C、SPI、PWM 调用
- OLED 的底层接口驱动
- IMU 的寄存器读写

新增文件放置规则：

- PID 相关放到 `algorithms/pid/`
- 卡尔曼与姿态滤波放到 `algorithms/kalman/`
- 数据协议、数据整理、转换逻辑放到 `algorithms/data_pipeline/`
- 如果后续出现新的独立算法模块，就在 `algorithms/` 下新建平级目录，不要再套一层 `control/filters/xxx`

### `drivers/`

这里放具体设备驱动，是“上层业务”和“底层 HAL”之间的第一层封装。

应放内容：

- IMU 读写接口
- 电机 PWM/方向控制封装
- OLED 刷新与显示封装
- 编码器计数读取封装

不应放内容：

- 系统流程控制
- 任务调度
- 与具体设备无关的通用算法

新增文件放置规则：

- IMU 相关放到 `drivers/imu/`
- 电机相关放到 `drivers/motor/`
- OLED 相关放到 `drivers/oled/`
- 新设备按同样方式在 `drivers/` 下新建平级目录，例如 `drivers/key/`、`drivers/beep/`、`drivers/encoder/`

### `os/`

这里放 RTOS 相关代码。

应放内容：

- FreeRTOS 配置
- 任务创建辅助封装
- 队列、信号量、定时器的统一封装

新增文件放置规则：

- FreeRTOS 相关统一放到 `os/freertos/`

### `hal/`

这里放与 STM32 平台直接相关的底层代码，是 CubeMX 生成区之外的底层支持层。

应放内容：

- CMSIS 相关内容
- HAL 二次封装
- 启动文件
- 链接脚本
- 平台公共底层适配

新增文件放置规则：

- CMSIS 相关放到 `hal/cmsis/`
- HAL 二次封装放到 `hal/hal_driver/`
- 启动文件放到 `hal/startup/`
- 链接脚本放到 `hal/linker/`

### `hardware/`

这里放板级资源定义和硬件映射，是“这块板子是什么样”的地方。

应放内容：

- `board.h` / `board.c`
- 引脚映射
- 板级初始化
- 时钟初始化的板级组织
- 外设连接说明

新增文件放置规则：

- 板级初始化代码放到 `hardware/board/`
- 接口定义、引脚表、连接说明放到 `hardware/interfaces/`

### `projects/`

这里不是业务代码主目录，而是工程入口目录。

#### `projects/cubemx/competition_board_v1/`

这里只放 CubeMX 生成相关内容：

- `.ioc`
- CubeMX 生成的 `Core/`
- CubeMX 生成的 `Drivers/`
- CubeMX 生成的工程文件
- 与生成工程强绑定的 CMake 入口

严格要求：

- 不要把长期业务逻辑堆在 CubeMX 生成目录里
- 如果某段代码是你手写并且长期维护的，应尽量抽到 `application/`、`algorithms/`、`drivers/`、`hardware/`

#### `projects/clion/`

这里只放 CLion 侧说明、工具链约定和必要的工程辅助文件。

严格要求：

- 不提交本地 IDE 状态垃圾文件
- 不把 CLion 工程目录当成业务代码目录

### `third_party/`

这里放第三方库源码或外部依赖。

当前约定：

- `u8g2` 放在 `third_party/u8g2/`

严格要求：

- 第三方原始库不要和自己写的驱动代码混放
- 自己对第三方库的封装，应优先放到 `drivers/` 或 `application/services/`

### `docs/`

这里放说明文档，不放可执行逻辑代码。

应放内容：

- 架构说明
- 开发流程
- 赛题拆解
- 调试记录
- 硬件接口说明

### `scripts/`

这里放构建、烧录、格式化、打包脚本。

### `tests/`

这里放测试代码、验证代码和回归测试记录。

## 新建文件到底该建在哪里

以后新增文件时，按下面的判断顺序走：

1. 这是 CubeMX 自动生成的吗？
   是：放 `projects/cubemx/competition_board_v1/`
2. 这是某个传感器、电机、OLED 的底层封装吗？
   是：放 `drivers/`
3. 这是 PID、滤波、数据处理这类可复用算法吗？
   是：放 `algorithms/`
4. 这是系统任务、状态机、业务流程吗？
   是：放 `application/`
5. 这是板级初始化、引脚映射、硬件资源描述吗？
   是：放 `hardware/`
6. 这是 STM32 启动、CMSIS、HAL 二次适配吗？
   是：放 `hal/`
7. 这是第三方库原始代码吗？
   是：放 `third_party/`
8. 这是开发说明、接口说明、调试记录吗？
   是：放 `docs/`

如果一个文件同时满足多个条件，优先看“它的主要职责”，不要看“它调用了谁”。

例如：

- 一个文件里主要是 `imu_read()`、`imu_init()`，即使里面用了很多数学运算，它仍然是 `drivers/imu/`
- 一个文件里主要是姿态融合和滤波，即使它的数据来自 IMU，它仍然是 `algorithms/kalman/`
- 一个文件里主要是创建任务和调度流程，即使它调用了 PID 和电机接口，它仍然是 `application/tasks/`

## 严格禁止

以下做法默认禁止：

- 把长期业务代码直接堆到 CubeMX 生成的 `Core/Src/`
- 在 `application/` 里直接写大量 HAL 细节
- 在 `drivers/` 里塞任务状态机和流程控制
- 在 `algorithms/` 里写 GPIO、I2C、SPI、PWM 直接操作
- 在仓库根目录随手放 `.c`、`.h`、`.cpp`、`.hpp`
- 再新增 `keil/`、`mdk/`、`iar/`、`vscode/` 等当前不用的工程入口目录
- 把第三方库源码和自己写的封装代码混在一个目录

## 推荐开发纪律

1. 先在 CubeMX 中维护硬件初始化和生成工程。
2. 再把长期维护逻辑往 `application/`、`algorithms/`、`drivers/`、`hardware/` 抽离。
3. 每加一个新模块，先判断它属于哪一层，再新建文件。
4. 如果一个目录开始同时承担两种职责，应立即拆分，而不是继续堆代码。

## 一句话原则

判断一个新文件该放哪，不要看它“调用了什么”，而要看它“本质上负责什么”。
