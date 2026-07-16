# ICM-42688 SPI驱动

面向STM32F407 HAL的ICM-42688六轴IMU驱动。默认采用200 Hz数据输出、DRDY逐样本读取和1 MHz定时器时间戳，适合小车姿态、倾倒和直线控制。驱动包含漏样与dt监测、窗口方差静止检测、在线零偏跟踪、完整3×3标定矩阵、多温度点补偿和按量程校验的参数存档。

## 文件

- `icm42688.c/.h`：传感器驱动、采样、标定和健康统计。
- `README.md`：CubeMX、接线、标定和测试说明。
- “姿态与运动分析模块”：滤波、四元数姿态、振动和健康输出。

## 采样方案

本版本选择DRDY方案，不同时启用FIFO：

1. ICM按配置的ODR产生样本。
2. 每个DRDY上升沿记录1 MHz时间戳并增加待处理计数。
3. 主循环看到待处理计数后立即读取最新14字节样本。
4. 若一次读取前累计多个DRDY，报告 `dropped_samples`。
5. 使用相邻DRDY时间戳计算真实 `dt_s`。

DRDY和FIFO是两条替代采样路径。小车200～500 Hz姿态处理优先使用DRDY；需要1 kHz原始振动完整记录时，应另做FIFO水位中断加SPI DMA，不能继续只读取最新数据。

默认配置：

```text
ODR                 = 200 Hz
理论周期            = 5000 us
内部UI低通          = ODR / 10，约20 Hz
芯片默认AAF         = 保持启用
软件姿态低通        = 20 Hz
软件Notch           = 默认关闭
```

可选 `200 Hz`、`500 Hz`或 `1 kHz`，但传感器ODR、软件滤波器 `sample_rate_hz`和任务处理频率必须一致。不要配置1 kHz后每10 ms才处理一次。

## 接线

| ICM-42688 | STM32F407VET6示例 | 说明 |
|---|---|---|
| `VCC/VDD` | `3.3V` | 禁止接5V |
| `GND` | `GND` | 必须共地 |
| `SCLK/SCL` | `PA5 / SPI1_SCK` | SPI时钟 |
| `SDO/AD0` | `PA6 / SPI1_MISO` | IMU到STM32 |
| `SDI/SDA` | `PA7 / SPI1_MOSI` | STM32到IMU |
| `CS` | `PA4 / GPIO Output` | 初始高电平 |
| `INT1` | 例如 `PB0 / EXTI0` | DRDY上升沿 |

模块使用3.3V电源和逻辑。电源旁放置0.1 uF去耦，IMU应刚性固定，远离电机大电流走线和松动结构。

## CubeMX配置

### SPI1

```text
Mode                 = Full-Duplex Master
Hardware NSS         = Software
Data Size            = 8 Bits
First Bit            = MSB First
Clock Polarity       = Low
Clock Phase          = 1 Edge
CRC                   = Disabled
SPI Clock             = 初测5~10 MHz，不超过芯片限制
```

即SPI Mode 0。CS配置为推挽输出、无上下拉、初始高电平。

### INT1

将INT1配置为：

```text
GPIO_EXTI
Rising Edge Trigger
No Pull
```

启用对应EXTI中断。若10 ms控制定时器优先级为3，IMU EXTI可设为5或6。EXTI回调只记录事件和时间戳，不进行SPI传输和姿态计算。

### TIM2微秒时间戳

推荐使用32位TIM2：

```text
Clock Source = Internal Clock
Counter Mode = Up
Prescaler    = TIM2输入时钟 / 1,000,000 - 1
Period       = 0xFFFFFFFF
Auto Reload Preload = Disable
```

不需要开启TIM2中断。初始化后启动：

```c
HAL_TIM_Base_Start(&htim2);

static uint32_t App_GetTimeUs(void *context)
{
    TIM_HandleTypeDef *timer = (TIM_HandleTypeDef *)context;
    return __HAL_TIM_GET_COUNTER(timer);
}
```

32位微秒计数约71分钟回绕一次，代码使用无符号差值，可以正常跨回绕计算短时间间隔。

## 初始化

```c
#include "icm42688.h"

static ICM42688_Handle imu;

static void App_IMU_Init(void)
{
    ICM42688_Config config;
    ICM42688_DefaultConfig(&config, &hspi1,
                           IMU_CS_GPIO_Port, IMU_CS_Pin);

    config.gyro_range = ICM42688_GYRO_500DPS;
    config.accel_range = ICM42688_ACCEL_4G;
    config.odr = ICM42688_ODR_200HZ;
    config.gyro_filter = ICM42688_FILTER_ODR_DIV_10;
    config.accel_filter = ICM42688_FILTER_ODR_DIV_10;
    config.use_data_ready_interrupt = true;
    config.data_ready_pin = IMU_INT_Pin;
    config.get_time_us = App_GetTimeUs;
    config.time_context = &htim2;

    if (ICM42688_Init(&imu, &config) != ICM42688_OK) {
        Error_Handler();
    }
}
```

初始化会复位芯片、检查 `WHO_AM_I=0x47`、配置量程/ODR/内部滤波/低噪声模式，并回读关键寄存器。INT1模式还会按数据手册清除 `INT_CONFIG1.INT_ASYNC_RESET`。

## DRDY回调与读取

```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    ICM42688_EXTICallback(&imu, GPIO_Pin);
}
```

主循环：

```c
ICM42688_Data sample;

while (1)
{
    ICM42688_Status status = ICM42688_ReadIfReady(&imu, &sample);

    if (status == ICM42688_OK) {
        /* sample.dt_s来自真实DRDY时间戳 */
        /* sample.dropped_samples非0表示中间样本已丢失 */
    } else if (status != ICM42688_ERROR_NOT_READY) {
        /* 记录SPI错误 */
    }

    (void)ICM42688_Process(&imu, HAL_GetTick());
}
```

当 `dropped_samples>0`时，ICM数据寄存器里只有最新样本，不能恢复中间角速度轨迹。姿态健康状态会降低置信度。若持续漏样，应提高任务处理频率，或改用FIFO方案。

## 安装方向

统一车体坐标：X向前、Y向左、Z向上。例如传感器Y朝前、X朝右、Z朝上：

```c
config.axis_map[0] = ICM42688_AXIS_Y;
config.axis_map[1] = ICM42688_AXIS_X;
config.axis_map[2] = ICM42688_AXIS_Z;
config.axis_sign[0] = 1;
config.axis_sign[1] = -1;
config.axis_sign[2] = 1;
```

标定参数是在映射后的车体坐标中生成的。修改轴映射后必须重新标定。

## 标定模型

每个量程使用独立 `ICM42688_CalibrationData`：

```text
gyro_corrected = gyro_matrix ×
                 (gyro_raw - temperature_bias - runtime_bias)

accel_corrected = accel_matrix ×
                  (accel_raw - accel_bias)
```

3×3矩阵同时容纳比例误差、三轴不正交和安装小角度误差。配置结构带陀螺量程和加速度量程标签，导入量程不匹配的参数会失败。

### 陀螺静态零偏

```c
ICM42688_StartGyroCalibration(&imu,
                              400U,
                              5U,
                              3.0f,
                              0.15f);
```

`ICM42688_Process()`非阻塞推进标定。驱动先建立静止统计窗口，再接受样本。阻塞兼容接口 `ICM42688_CalibrateGyro()`只建议用于单模块测试。

标定期间由 `ICM42688_Process()`消费DRDY并读取样本，应用层应暂停普通的 `ICM42688_ReadIfReady()`调用，避免两个流程争抢同一个数据就绪事件。

### 加速度计六面标定

依次让车体坐标的 `+X、-X、+Y、-Y、+Z、-Z`竖直向上，每个姿态静止采集一组未标定加速度均值：

```c
float face_mean[ICM42688_ACCEL_FACE_COUNT][3];

/* 填充六个姿态的三轴均值后 */
ICM42688_CalculateAccelSixFace(&imu, face_mean);
```

算法使用六组完整三轴向量求3×3逆矩阵，不仅计算偏置和比例，也会估计轴间耦合。六个姿态必须稳定、接近正交且没有振动。

### 陀螺比例和交叉轴标定

需要转台或可靠的已知角速度参考。分别绕X/Y/Z以相同的正负参考角速度旋转，记录六组三轴未标定角速度均值：

```c
float rate_mean[ICM42688_ACCEL_FACE_COUNT][3];

ICM42688_CalculateGyroReference(&imu,
                                rate_mean,
                                90.0f); /* 参考90 dps */
```

没有已知转速设备时，不要伪造比例标定数据，保留单位矩阵比错误矩阵更可靠。

### 多温度点补偿

在不同稳定温度下保持IMU静止，记录当前未标定三轴陀螺零偏：

```c
float bias_dps[3] = {bias_x, bias_y, bias_z};
ICM42688_AddTemperaturePoint(&imu, temperature_c, bias_dps);
```

最多保存8个温度点，内部按温度排序。运行时在相邻温度点之间线性插值，超出记录范围时使用最近端点。建议覆盖冷机、常温和电机运行后的稳定温度。

### 外部离线矩阵

高精度椭球拟合或实验室标定可以直接写入矩阵：

```c
ICM42688_SetCalibrationMatrices(&imu,
                                gyro_matrix,
                                accel_bias_g,
                                accel_matrix);
```

### 保存和加载

```c
ICM42688_CalibrationData calibration;

ICM42688_ExportCalibration(&imu, &calibration);
/* 保存整个结构到统一Flash参数区 */

/* 启动时读取后 */
if (ICM42688_ImportCalibration(&imu, &calibration) != ICM42688_OK) {
    /* CRC、版本、结构大小或量程不匹配，重新标定 */
}
```

切换量程时应加载对应量程的独立参数，不要共用一个标定块。

## 可靠静止检测

默认每300 ms形成一个统计窗口，连续两个窗口满足以下全部条件后才判定静止：

- 三轴平均角速度合成模长较小。
- 平均加速度模长接近1 g。
- 三轴陀螺方差分别低于阈值。
- 三轴加速度方差分别低于阈值。
- 窗口中没有严重漏样。

```c
const ICM42688_StationaryState *stationary =
    ICM42688_GetStationaryState(&imu);

if (stationary->stationary) {
    /* 明确静止 */
}
```

在线零偏学习只在该状态成立时进行，默认学习率为0.001。缓慢真实转动会产生非零窗口均值，不能仅凭低瞬时角速度更新零偏。

## 统计和健康数据

样本直接提供：

```text
timestamp_us / dt_s
dropped_samples
gyro_saturated
stationary
calibration_valid
calibration_flags
temperature_compensated
runtime_bias_tracking
applied_gyro_bias_dps[3]
```

驱动统计提供：

```c
const ICM42688_Statistics *statistics = ICM42688_GetStatistics(&imu);

statistics->dropped_samples;
statistics->dt_anomalies;
statistics->gyro_saturations;
statistics->spi_errors;
statistics->recoveries;
statistics->runtime_bias_updates;
```

连续SPI错误达到阈值后，`ICM42688_Process()`会尝试软件复位和重新配置。持续故障时整车控制仍应进入安全状态。

## 测试顺序

1. 确认 `WHO_AM_I=0x47`。
2. 确认TIM2每1 ms增加约1000计数。
3. 200 Hz静止读取，确认 `dt_s`约0.005且无持续漏样。
4. 分别旋转三轴，检查映射和符号。
5. 记录静止窗口均值、方差和零偏。
6. 完成六面加速度标定并检查六个姿态模长接近1 g。
7. 在有条件时完成已知转速和多温度点标定。
8. 接入姿态模块，观察四元数、Roll/Pitch/Yaw和健康状态。

ICM-42688没有磁力计。六轴IMU可以稳定Roll/Pitch，但Yaw长期准确必须使用已校准磁力计、双天线GNSS、视觉、UWB、外部光学或其他可观测航向来源。

## Initial gyro calibration behavior

`ICM42688_StartGyroCalibration()` starts a non-blocking 400-sample bias
calibration in the hardware test. Keep the sensor still for about 2-3 seconds
after reset and verify `ID:47`, `CAL:5`, and an increasing `A` counter until
`A:400/400`.

Initial calibration uses its own acceptance limits (`3 dps` gyro magnitude and
`0.15 g` acceleration-norm tolerance). It must not depend on the runtime
stationary detector, because that detector uses the gyro bias that calibration
is trying to determine. The runtime stationary detector remains active after
calibration completes.
