# D153B（TB6612FNG）双电机驱动模块

本模块用于 STM32F407VET6，通过 STM32 HAL 库控制一片 TB6612FNG。代码封装了以下功能：

- A、B 两路电机独立正转和反转
- A、B 两路 PWM 占空比控制
- 带符号占空比控制，范围为 `-100~100`
- 滑行停止（Coast）
- 短刹车（Brake）
- 待机和唤醒
- STBY唤醒后的非阻塞稳定等待
- 两路PWM预装载和同步更新
- 拒绝非零占空比直接反向
- 左右电机安装方向独立反相
- 参数检查、初始化状态检查和 HAL 错误返回

这里的“占空比”只是电机驱动量，不是小车速度。后续速度闭环模块应根据编码器速度计算 PID 输出，再调用本模块设置占空比。

## 1. D153B 硬件连接

D153B 集成了 TB6612FNG、5V 稳压、电源开关、电源电压采样电路和两组 MG310 六芯接口。本工程使用的电源路径为：

```text
6S锂电池 -> LM2596降压至12.0V -> D153B VM -> MG310电机
```

6S 锂电池满电电压是 `25.2V`，绝对不能直接连接 D153B。TB6612FNG 的 `VM` 推荐工作范围为 `4.5~13.5V`，绝对最大值为 `15V`。

### 1.1 电源和电机接线

首次测试时先关闭 D153B 电源开关，并在断电状态下完成接线：

| 连接端 | 接线位置 | 说明 |
|---|---|---|
| 6S 锂电池正、负极 | LM2596 输入正、负极 | 6S 满电为25.2V，确认 LM2596 输入耐压足够 |
| LM2596 `OUT+` | D153B 顶部 `VM` | 接入前测量并确认是 `12.0V` |
| LM2596 `OUT-` | D153B 顶部 `GND2` | 电机电源地 |
| STM32 `GND` | D153B `GND1` | STM32和D153B必须共地 |
| MG310 六芯插头 | D153B 电机A白色接口 | 首次只接一台电机并架空车轮 |
| D153B `5V` | 首次测试不接 | STM32先由USB或ST-Link供电 |
| D153B `ADC`、`E1A/E1B`、`E2A/E2B` | 首次测试不接 | 先只验证方向、PWM、刹车和待机 |

D153B 下方螺钉端子是电源输入的并联输出，供多个模块级联使用，首次测试不需要连接。

如果后续脱离 USB/ST-Link 独立运行，可以使用 D153B 的 `5V` 输出连接 STM32 开发板的 `5V` 输入，但必须先确认开发板供电方式。不得把 D153B 的 5V 输出与 USB、ST-Link 或其他 5V 电源直接并联。

MG310 使用配套六芯排线时直接插入带防呆结构的电机接口。只使用裸电机线时，电机 A 接 `AO1/AO2`，电机 B 接 `BO1/BO2`；交换两根电机线只会改变实际旋转方向。

### 1.2 D153B 控制线

下面的引脚分配避开 ICM-42688 使用的 SPI1 和中断引脚，可从单模块测试直接沿用到整车联调：

| D153B | STM32F407VET6 | 功能 |
|---|---|---|
| `STBY` | `PC0` | 高电平工作，低电平待机 |
| `AIN1` | `PD0` | A路方向控制 |
| `AIN2` | `PD1` | A路方向控制 |
| `PWMA` | `PC6/TIM3_CH1` | A路PWM |
| `BIN1` | `PD2` | B路方向控制 |
| `BIN2` | `PD3` | B路方向控制 |
| `PWMB` | `PC7/TIM3_CH2` | B路PWM |
| `GND1` | STM32 `GND` | 控制信号参考地 |

虽然首次只连接电机 A，当前驱动代码初始化时会检查并启动 A、B 两路 PWM，因此 B 路 GPIO 和 `TIM3_CH2` 也必须配置。

建议在 `STBY` 与 GND 之间增加 `10kΩ` 下拉电阻，确保 STM32 上电、复位和下载程序期间 D153B 保持待机。D153B 已带必要的滤波电容；如果 12V 线路较长或启动时电压跌落，可在模块电源入口附近增加 `470~1000uF` 电解电容。

D153B 标注的 `5V/5A` 是板载 5V 稳压输出能力，不是电机驱动电流。TB6612FNG 单通道平均输出能力约为 `1.2A`、峰值约为 `3.2A`。确认 MG310 的启动和堵转电流没有超过 TB6612FNG 与 LM2596 的能力，测试过程中禁止用手堵转电机。

## 2. STM32CubeMX 配置

以下配置以 STM32F407VET6、TIM3 和 20kHz PWM 为例。A、B 两路必须使用同一个定时器的不同通道，驱动通过预装载寄存器一次提交两路CCR，减少左右电机更新时间差。引脚可以更换，只需同步修改初始化结构中的端口、引脚、定时器和通道。

### 2.1 时钟配置

1. 在 `Clock Configuration` 中将系统时钟配置为 `168MHz`。
2. APB1 Prescaler 通常设为 `/4`，此时 APB1 外设时钟为 `42MHz`，TIM3 定时器时钟为 `84MHz`。
3. 最终以 CubeMX 时钟树中显示的 `APB1 Timer clocks` 为准。

### 2.2 GPIO配置

将以下引脚配置为 `GPIO_Output`：

| 引脚 | User Label | 输出初始电平 | GPIO mode | Pull |
|---|---|---|---|---|
| `PD0` | `TB_AIN1` | Low | Output Push Pull | No pull |
| `PD1` | `TB_AIN2` | Low | Output Push Pull | No pull |
| `PD2` | `TB_BIN1` | Low | Output Push Pull | No pull |
| `PD3` | `TB_BIN2` | Low | Output Push Pull | No pull |
| `PC0` | `TB_STBY` | Low | Output Push Pull | No pull |

`TB_STBY` 的初始电平必须为 Low，防止上电或复位时电机误动作。

### 2.3 TIM3 PWM配置

1. 在 `Timers > TIM3` 中启用 `PWM Generation CH1` 和 `PWM Generation CH2`。
2. 将 `PC6` 配置为 `TIM3_CH1`，连接 `PWMA`。
3. 将 `PC7` 配置为 `TIM3_CH2`，连接 `PWMB`。
4. 设置 `Counter Mode = Up`、`Clock Division = DIV1`。
5. 两个通道均设置 `PWM mode 1`、`Pulse = 0`、`Polarity = High`、`Fast Mode = Disable`。
6. 不需要开启 TIM3 中断，本驱动直接修改比较寄存器。

HAL 的 PWM 通道初始化通常会开启输出比较预装载，驱动初始化时也会再次设置 `OCxPE`。`TB6612_SetSignedDuties()` 写入两路预装载寄存器后统一产生更新事件，因此整车控制应优先使用双路接口，不要在同一个控制周期内分别调用两次单路接口。

PWM频率公式：

```text
PWM频率 = 定时器时钟 / ((Prescaler + 1) * (Period + 1))
```

当 TIM3 时钟为 `84MHz` 时，设置：

```text
Prescaler = 0
Counter Period = 4199
PWM频率 = 84000000 / (1 * 4200) = 20000Hz
```

20kHz 高于大多数人的听觉范围，适合电机控制。如果实际定时器时钟不是84MHz，需要根据公式重新计算 Period。

### 2.4 生成工程

1. 在 `Project Manager` 中选择 STM32CubeIDE 或自己的编译工具链。
2. 在 `Code Generator` 中勾选 `Keep User Code when re-generating`。
3. 生成代码，确认 `MX_GPIO_Init()` 和 `MX_TIM3_Init()` 已出现。
4. 将 `tb6612.h` 加入工程头文件搜索路径，将 `tb6612.c` 加入工程源文件编译列表。
5. 本模块直接包含 `stm32f4xx_hal.h`，工程必须启用 HAL 驱动。

## 3. 主函数初始化

CubeMX给GPIO设置了 User Label 后，会在 `main.h` 中生成类似 `TB_AIN1_Pin` 和 `TB_AIN1_GPIO_Port` 的宏。下面的配置代码应放在用户代码区，避免重新生成工程时被覆盖。

```c
/* USER CODE BEGIN Includes */
#include "tb6612.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
static TB6612_HandleTypeDef htb6612;
/* USER CODE END PV */

/* USER CODE BEGIN 0 */
static void App_TB6612_Init(void)
{
    const TB6612_ConfigTypeDef config = {
        .standby_port = TB_STBY_GPIO_Port,
        .standby_pin = TB_STBY_Pin,
        .wake_stabilization_ms = 1U,
        .motor = {
            [TB6612_MOTOR_A] = {
                .in1_port = TB_AIN1_GPIO_Port,
                .in1_pin = TB_AIN1_Pin,
                .in2_port = TB_AIN2_GPIO_Port,
                .in2_pin = TB_AIN2_Pin,
                .pwm_timer = &htim3,
                .pwm_channel = TIM_CHANNEL_1,
                .reverse_polarity = false
            },
            [TB6612_MOTOR_B] = {
                .in1_port = TB_BIN1_GPIO_Port,
                .in1_pin = TB_BIN1_Pin,
                .in2_port = TB_BIN2_GPIO_Port,
                .in2_pin = TB_BIN2_Pin,
                .pwm_timer = &htim3,
                .pwm_channel = TIM_CHANNEL_2,
                .reverse_polarity = true
            }
        }
    };

    if (TB6612_Init(&htb6612, &config) != TB6612_STATUS_OK)
    {
        Error_Handler();
    }

    if (TB6612_WakeUp(&htb6612) != TB6612_STATUS_OK)
    {
        Error_Handler();
    }
}
/* USER CODE END 0 */
```

在所有 CubeMX 外设初始化完成后调用：

```c
MX_GPIO_Init();
MX_TIM3_Init();

/* USER CODE BEGIN 2 */
App_TB6612_Init();
/* USER CODE END 2 */
```

差速小车左右电机通常镜像安装，因此示例将B路的 `reverse_polarity` 设为 `true`。如果执行“前进”时某个车轮反转，只需切换对应电机的该参数，无需修改驱动代码或交换控制逻辑。

## 4. 常用函数

### 4.1 单电机方向和占空比

```c
/* A路逻辑正转，30%占空比 */
TB6612_Run(&htb6612,
           TB6612_MOTOR_A,
           TB6612_DIRECTION_FORWARD,
           30U);

/* A路在当前方向改为50%占空比 */
TB6612_SetDuty(&htb6612, TB6612_MOTOR_A, 50U);

/* 占空比为0的语义固定为滑行停止，不是短刹车 */
TB6612_SetDuty(&htb6612, TB6612_MOTOR_A, 0U);
```

`TB6612_SetDuty(..., 0U)` 会调用 `TB6612_Coast()`：PWM清零、IN1/IN2均拉低并将模式记录为 `COAST`。短刹车只能通过 `TB6612_Brake()` 或 `TB6612_StopAll(..., TB6612_STOP_BRAKE)` 显式请求。

当电机仍有非零正向占空比时，`TB6612_SetDirection(...REVERSE)`、`TB6612_Run(...REVERSE)` 和负的 `TB6612_SetSignedDuty()` 都会返回 `TB6612_STATUS_ERROR_STATE`，不会直接反向。整车运行必须使用“左右轮速度闭环”模块，让它先把占空比按斜坡降到0、根据编码器确认停稳、保持稳定时间后再反向。

短刹车状态也不能直接调用 `Run()` 恢复运行。应先调用 `TB6612_Coast()` 清除100%刹车PWM，再由上层确认机械状态。`TB6612_SetDirection()` 在滑行或刹车模式下会先强制清零PWM，再设置新的方向脚，避免刹车状态的100%PWM被意外带入运行模式。

### 4.2 带符号占空比

带符号接口最适合后续PID输出：正数表示逻辑正转，负数表示逻辑反转，0表示滑行停止。

```c
TB6612_SetSignedDuty(&htb6612, TB6612_MOTOR_A, 40);  /* 正转40% */
TB6612_SetSignedDuty(&htb6612, TB6612_MOTOR_A, 0);   /* 滑行停止 */
/* 确认电机已经停稳后才允许请求反转 */
TB6612_SetSignedDuty(&htb6612, TB6612_MOTOR_A, -25); /* 反转25% */

/* 同时设置左右电机，适合整车控制层调用 */
TB6612_SetSignedDuties(&htb6612, 35, 35);
```

`TB6612_SetSignedDuties()` 会把输入限制检查在 `-100~100`，并同步提交左右PWM。该底层接口只阻止“软件仍在输出非零占空比时直接反向”，无法知道机械转子是否已经停稳；机械停稳必须由编码器和上层换向状态机判断。

### 4.3 停止、刹车和待机

```c
/* 单路滑行停止 */
TB6612_Coast(&htb6612, TB6612_MOTOR_A);

/* 单路短刹车 */
TB6612_Brake(&htb6612, TB6612_MOTOR_A);

/* 两路滑行停止 */
TB6612_StopAll(&htb6612, TB6612_STOP_COAST);

/* 两路短刹车 */
TB6612_StopAll(&htb6612, TB6612_STOP_BRAKE);

/* 先停止两路，再拉低STBY */
TB6612_EnterStandby(&htb6612);

/* 退出待机。唤醒不会自动恢复之前的占空比 */
TB6612_WakeUp(&htb6612);

/* 稳定时间到达后才允许非零PWM，不阻塞CPU */
if (TB6612_IsReady(&htb6612)) {
    TB6612_SetSignedDuties(&htb6612, 20, 20);
}
```

滑行停止时电机输出为高阻态，小车依靠惯性减速；短刹车会短接电机绕组，停车更快，但电流冲击和机械冲击更大。紧急停止可以使用短刹车，普通停车和调试优先使用滑行停止。

## 5. D153B 单电机硬件测试

### 5.1 无电机检查

1. 关闭 D153B 电源开关，暂时拔下电机。
2. 断开 D153B 后测量 LM2596 输出，确认是 `12.0V`，并确认输出正负极没有接反。
3. 连接 D153B 后打开电源开关，测量 `VM-GND2`，应接近 `12V`。
4. 使用 USB 或 ST-Link 给 STM32 供电，确认 STM32 GND 与 D153B `GND1` 已连接。
5. 下载程序，确认复位期间 `STBY` 为低电平，`AIN1/AIN2/BIN1/BIN2` 初始均为低电平。
6. 调用 `App_TB6612_Init()` 后，在未连接电机的情况下调用 `TB6612_Run(&htb6612, TB6612_MOTOR_A, TB6612_DIRECTION_FORWARD, 20U)`，使用示波器或逻辑分析仪确认 `PWMA` 为20kHz、20%占空比。
7. 测量完成后调用 `TB6612_Coast(&htb6612, TB6612_MOTOR_A)`，确认 `PWMA` 回到0%且 `AIN1/AIN2` 均为低电平，再断电连接电机。

### 5.2 单电机接线

1. 关闭 D153B 电源开关并断开电池。
2. 将一台 MG310 插入 D153B 的电机 A 六芯接口，电机 B 保持断开。
3. 将车轮或电机输出轴可靠架空，保证正反转时不会碰到桌面、电线和人员。
4. 首次测试不连接编码器 `E1A/E1B` 和电压采样 `ADC`。
5. 接通 STM32，再接通电池并打开 D153B 电源开关。

### 5.3 一次性测试程序

在 `MX_GPIO_Init()`、`MX_TIM3_Init()` 和 `App_TB6612_Init()` 完成后执行以下代码。`App_TB6612_Init()` 唤醒STBY后不会阻塞，但非零PWM必须等 `.wake_stabilization_ms` 到达；下面3秒等待已经覆盖稳定时间。程序依次验证20%正转、40% PWM、滑行停止、20%反转、短刹车和待机：

```c
HAL_Delay(3000);

/* A路正转20% */
if (TB6612_Run(&htb6612,
               TB6612_MOTOR_A,
               TB6612_DIRECTION_FORWARD,
               20U) != TB6612_STATUS_OK)
{
    Error_Handler();
}
HAL_Delay(2000);

/* 保持方向并增加到40%，验证PWM调速 */
if (TB6612_SetDuty(&htb6612,
                   TB6612_MOTOR_A,
                   40U) != TB6612_STATUS_OK)
{
    Error_Handler();
}
HAL_Delay(2000);

/* 滑行停止，等待电机基本停稳 */
if (TB6612_Coast(&htb6612,
                 TB6612_MOTOR_A) != TB6612_STATUS_OK)
{
    Error_Handler();
}
HAL_Delay(2000);

/* A路反转20% */
if (TB6612_Run(&htb6612,
               TB6612_MOTOR_A,
               TB6612_DIRECTION_REVERSE,
               20U) != TB6612_STATUS_OK)
{
    Error_Handler();
}
HAL_Delay(2000);

/* 短刹车只保持200ms，避免长时间冲击 */
if (TB6612_Brake(&htb6612,
                 TB6612_MOTOR_A) != TB6612_STATUS_OK)
{
    Error_Handler();
}
HAL_Delay(200);

/* 内部先让A、B两路滑行停止，再拉低STBY */
if (TB6612_EnterStandby(&htb6612) != TB6612_STATUS_OK)
{
    Error_Handler();
}
```

测试代码只执行一次，不要放进无延时的 `while (1)` 中重复运行。这里使用 `HAL_Delay()` 是为了清晰验证单模块功能；整车工程必须改用定时任务或非阻塞状态机，不能让电机测试延时阻塞10ms控制周期。

### 5.4 预期现象和判定

| 测试阶段 | 预期现象 |
|---|---|
| 正转20% | 电机低速沿一个方向旋转 |
| 正转40% | 转速明显高于20%阶段 |
| 滑行停止 | 输出进入高阻态，电机依靠惯性停止 |
| 反转20% | 电机停稳后沿相反方向旋转 |
| 短刹车200ms | 停止速度明显快于滑行停止 |
| 待机 | `STBY` 变为低电平，PWM和方向命令不能驱动电机 |

`TB6612_DIRECTION_FORWARD` 表示软件定义的逻辑正转，不保证对应车轮物理前进。如果方向相反，将 A 路配置中的 `reverse_polarity` 改为 `true`，不需要修改底层方向控制代码。

测试期间测量 D153B `VM-GND2`，运行时应接近12V。每个阶段检查 D153B、LM2596 和 MG310 的温升。出现以下任一情况应立即关闭 D153B 电源开关：

- 12V 电源明显跌落或反复波动
- STM32 复位或程序异常重启
- 电机、D153B 或 LM2596 快速发热
- 出现异响、焦味、冒烟或接线发热

禁止用手抓住或堵转 MG310。单电机测试通过后，再连接电机 B，并从20%占空比开始重复测试；最后才能进行双电机同时启动测试。

## 6. 返回值

| 返回值 | 含义 |
|---|---|
| `TB6612_STATUS_OK` | 调用成功 |
| `TB6612_STATUS_ERROR_NULL` | 传入了空指针 |
| `TB6612_STATUS_ERROR_PARAM` | 电机编号、方向、占空比或配置错误 |
| `TB6612_STATUS_ERROR_STATE` | 尚未初始化、STBY仍在稳定等待、待机状态，或请求非零PWM直接反向 |
| `TB6612_STATUS_ERROR_HAL` | HAL PWM启动或停止失败 |

调试阶段应检查函数返回值。发布版本中，至少要检查初始化、唤醒和紧急停止相关调用。
