# 五档速度误差测试

模块记录每档稳态速度样本，计算平均速度、平均绝对误差、最大绝对误差和通过状态。误差定义为：

```text
abs(当前小车速度 - 设定速度) / abs(设定速度) * 100%
```

默认验收应设置 `error_limit_percent=5.0`。为避免把启动过程算入稳态误差，每档先运行约2秒，速度稳定后再开始采样。

```c
FiveSpeedTest_Init(&test, 5.0f, 300U); /* 10ms采样，至少3秒 */

/* 第1档稳定后 */
FiveSpeedTest_Start(&test, 1U, CarState_GetTargetSpeed(&car));

/* 每10ms，与速度计算同周期 */
FiveSpeedTest_AddSample(&test, SpeedEstimator_GetCarSpeed(&speed));

/* 采样3~5秒后 */
FiveSpeedTest_Finish(&test);
const FiveSpeedTest_Result *r = FiveSpeedTest_GetResult(&test, 1U);
```

## 推荐测试流程

1. 充满电并记录电池电压，选择平整、长度足够的场地。
2. 逐档执行：加速2秒、稳定采样5秒、停车。
3. 同时用VOFA保存目标速度、当前速度、左右轮速度、电池电压和PWM。
4. 五档全部完成后检查 `FiveSpeedTest_AllPassed()`。
5. 分别在高电量和低电量状态重复，验证前馈与积分能抵消电压变化。
6. 前进验收通过后再做后退测试；反向测试时目标速度和当前速度都使用负值。

本模块无CubeMX配置。最大误差判定比平均误差严格，场地接缝造成的瞬时扰动会反映在结果中；正式记录应保留原始VOFA数据，并注明采样周期、轮径、计数参数、PID参数和电池电压。
