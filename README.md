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

## 分支与合并规范

本仓库采用接近图中所示的分工流程，但分支名统一使用：

- `main`
- `develop`
- `feature/*`

其中：

- `main` 只保存稳定版本、可回退版本、已确认可用的阶段性成果
- `develop` 用于功能合并、联调过渡、阶段测试
- `feature/*` 用于单个成员负责的单个功能开发

### 各分支职责

#### `main`

`main` 是稳定分支，不是日常乱改分支。

只允许放：

- 已经通过联调和实际测试的代码
- 明确可回退的阶段版本
- 需要打标签的里程碑版本

严格要求：

- 不直接在 `main` 上开发功能
- 不把未经测试的功能直接合并到 `main`
- 每次从 `develop` 合入 `main` 后，应打版本标签，例如 `v0.1`、`v0.2`、`v1.0`

#### `develop`

`develop` 是集成分支，用于把各功能分支合并起来做联调、检查和过渡。

主要用途：

- 合并多个 `feature` 分支
- 进行模块联调
- 进行阶段性冒烟测试
- 给负责人做代码审查和实际板级测试

严格要求：

- 日常功能开发不要直接在 `develop` 上做
- `develop` 允许短期不稳定，但必须始终可定位问题来源
- 每次合入 `feature` 后，必须尽快完成编译检查和基本联调

#### `feature/*`

每个开发者、每项明确功能，原则上对应一个独立 `feature` 分支。

适合放在 `feature` 分支上的工作：

- 一个驱动模块
- 一个算法模块
- 一个任务模块
- 一个明确的小范围修复

严格要求：

- 一个分支只做一类事情，不要把多个无关功能混在同一个分支
- 功能没完成前不要提前把半成品塞进 `develop`
- 分支生命周期尽量短，完成后尽快发起合并请求

### 分支命名规则

以后创建分支时，默认使用下面的命名格式：

- `feature/imu-driver`
- `feature/motor-control`
- `feature/oled-ui`
- `feature/kalman-filter`
- `feature/app-state-machine`

命名原则：

- 用英文或英文缩写
- 名字直接体现功能，不要写成无意义名称
- 不要使用 `test1`、`newbranch`、`zhangrui-1` 这类无法看出职责的名字

### 创建分支的要求

1. 新功能开发一律从 `develop` 拉出新的 `feature` 分支。
2. 不要从旧的 `feature` 分支再分叉出新的功能分支。
3. 如果 `develop` 已经过旧，先同步再开新分支。
4. 如果当前任务不是新功能，而是修某个功能分支自己的问题，就直接在原 `feature` 分支上继续提交。

推荐流程：

1. 先更新本地 `develop`
2. 从 `develop` 创建自己的 `feature/xxx`
3. 在 `feature/xxx` 上完成开发、自测、整理提交
4. 发起合并请求到 `develop`
5. `develop` 联调稳定后，再合并到 `main`
6. 合并到 `main` 后打版本标签

### 合并请求要求

默认合并方向：

- `feature/*` -> `develop`
- `develop` -> `main`

不要默认这样做：

- `feature/*` -> `main`
- 本地直接把未审查功能推到 `main`

#### `feature/*` 合并到 `develop` 前必须满足

- 本功能边界明确，变更内容单一
- 至少完成基本自测
- 能正常编译，或至少说明当前不能编译的具体原因
- README 中的目录规范没有被破坏
- 没有把长期业务代码错误塞进 CubeMX 生成目录

合并请求描述至少写清楚：

- 这次做了什么
- 改了哪些目录
- 如何验证
- 现在还有什么未完成或已知风险

#### `develop` 合并到 `main` 前必须满足

- 关键功能已经合并完成
- 至少完成一轮联调
- 负责人或主控人员完成代码审查
- 在真实板子或真实环境完成实际测试
- 当前版本具备明确的可回退意义

### 代码审查与责任要求

参考图中的分工思路，`develop` 不是简单中转站，而是“功能汇合和问题定位层”。

因此要求：

- 每个成员对自己的 `feature` 分支负责
- 合入 `develop` 前先做自查
- 负责人重点审查 `develop`
- 发现问题时优先定位到具体 `feature` 分支，而不是在 `main` 上硬改

### 版本管理要求

版本标签只打在 `main` 上。

推荐规则：

- 小阶段可用版本：`v0.1`、`v0.2`、`v0.3`
- 比赛前完整稳定版本：`v1.0`

每次打标签时，应确保：

- 可以重新检出这个版本
- 可以明确知道这个版本对应的板级状态和功能状态
- 出问题时可以快速回退

### 严格禁止的分支行为

- 直接在 `main` 上长期开发
- 多个成员共用一个长期不清晰的 `feature` 分支
- 一个 `feature` 分支里同时塞驱动、算法、UI、调参等多类无关内容
- 不经过 `develop` 就把普通功能直接并到 `main`
- 合并请求不写变更范围和验证方式
- 合并后无法说清问题来自哪个分支

## 一句话原则

判断一个新文件该放哪，不要看它“调用了什么”，而要看它“本质上负责什么”。
