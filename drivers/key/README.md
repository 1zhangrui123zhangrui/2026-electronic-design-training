# 按键扫描和消抖

模块支持最多8个独立按键，提供按下、释放、长按事件。扫描过程非阻塞，使用无符号时间差，能正确处理 `HAL_GetTick()` 回绕。

## CubeMX配置

1. 将按键引脚配置为 `GPIO_Input`。
2. 推荐按键一端接GND、GPIO设为 `Pull-up`，配置中的 `active_low=true`。
3. 若板上已有外部上拉，CubeMX可设 `No pull`。
4. 本模块轮询GPIO，不需要EXTI和NVIC中断。

## 使用方法

```c
#include "key_scan.h"
enum { KEY_FORWARD, KEY_REVERSE, KEY_UP, KEY_DOWN, KEY_STOP, KEY_COUNT };
static KeyScan_Handle keys;

const Key_Config cfg[KEY_COUNT] = {
    { KEY_F_GPIO_Port, KEY_F_Pin, true },
    { KEY_R_GPIO_Port, KEY_R_Pin, true },
    { KEY_UP_GPIO_Port, KEY_UP_Pin, true },
    { KEY_DOWN_GPIO_Port, KEY_DOWN_Pin, true },
    { KEY_STOP_GPIO_Port, KEY_STOP_Pin, true }
};
KeyScan_Init(&keys, cfg, KEY_COUNT, 20U, 800U, HAL_GetTick());

/* 主循环每1~5ms调用 */
KeyScan_Update(&keys, HAL_GetTick());
uint8_t event = KeyScan_GetEvents(&keys, KEY_FORWARD);
if ((event & KEY_EVENT_PRESSED) != 0U) { /* 前进命令 */ }
```

`KeyScan_GetEvents()`读取后会清除事件；同一事件如果有多个使用者，只能由一个上层模块集中读取并分发。消抖时间建议15~30ms，长按时间建议600~1000ms。不要在按键处理函数中使用 `HAL_Delay()`。
