# JGB37_520_and_HYSRF05

基于 STM32F103C8T6 + HAL 库的项目：JGB37-520 编码器电机 + 抓夹舵机 + HY-SRF05 超声波测距。

- 工具链：Keil MDK（ARMCC V5.06 / AC5）
- 系统时钟：HSE 8MHz × PLL9 = 72MHz
- CubeMX 工程：`JGB37_520_and_HYSRF05.ioc`

## 引脚分配

| 功能          | 引脚                 | 说明                 |
| ------------- | -------------------- | -------------------- |
| 电机 PWM      | PA0（TIM2_CH1）      | JGB37-520 调速       |
| 电机方向 AIN1 | PB5                  | 方向控制             |
| 电机方向 AIN2 | PB6                  | 方向控制             |
| 电机使能 STBY | PB11                 | 高电平使能驱动板     |
| 抓夹舵机 PWM  | PB9（TIM4_CH4）      | 舵机控制             |
| 串口          | PA9 / PA10（USART1） | 115200               |
| LED           | PC13                 | 开漏输出，低电平点亮 |
| 超声波 TRIG   | PA3                  | 输出                 |
| 超声波 ECHO   | PA2                  | 输入                 |

## 超声波测距库 `UltraSound`

封装自 csbcs 项目，非阻塞设计，主循环里调一个函数即可。

| 文件                    | 作用                                |
| ----------------------- | ----------------------------------- |
| `Core/Inc/UltraSound.h` | 接口 + 引脚 / 定时器 / 量程等可调宏 |
| `Core/Src/UltraSound.c` | 非阻塞状态机实现                    |

### 使用

1. 在用到测距的 `.c` 文件里 `#include "UltraSound.h"`（`main.c` 已加好）。
2. 主循环里直接调用：

```c
while (1)
{
    uint16_t d = UltraSound_get_dis();    // 非阻塞，立即返回，单位 mm
    if (d != ULTRASOUND_INVALID_DISTANCE) // 0 = 还没测到 / 本次无效
    {
        // 用 d 做避障 / 测距逻辑
    }
    // ... 电机 / 舵机 / 串口照常处理，不受测距影响 ...
}
```

首次调用会自动初始化（配置 PA2/PA3、启动 TIM3），无需手动 `UltraSound_init()`。

### 原理与行为

- `UltraSound_get_dis()` 每次调用立即返回，内部状态机后台完成：
  `发 TRIG → 等 ECHO 上升沿 → 量高电平宽度 → 换算成 mm`。
- 声速按 340 m/s 计，`距离 mm = 脉宽 us × 17 / 100`，分辨率 0.17 mm。
- 有效量程 20 ~ 4500 mm；无回波（50 ms 超时）、超量程、盲区一律返回 `0`。
- 两次测距自动间隔 ≥ 60 ms，防止上一次回波串扰。
- 返回值始终是“最近一次已完成”的结果；正在测量时返回上一次的值。

### 可调参数（`UltraSound.h` 顶部）

| 宏                                    | 默认          | 说明             |
| ------------------------------------- | ------------- | ---------------- |
| `US_TRIG_GPIO_PORT` / `US_TRIG_PIN`   | GPIOA / PIN_3 | TRIG 输出        |
| `US_ECHO_GPIO_PORT` / `US_ECHO_PIN`   | GPIOA / PIN_2 | ECHO 输入        |
| `US_TIM`                              | TIM3          | 1MHz 时基定时器  |
| `US_TRIG_PULSE_US`                    | 12            | TRIG 高电平宽度  |
| `US_ECHO_TIMEOUT_MS`                  | 50            | 单次测距超时     |
| `US_MIN_INTERVAL_MS`                  | 60            | 两次测距最小间隔 |
| `US_MIN_VALID_MM` / `US_MAX_VALID_MM` | 20 / 4500     | 有效量程         |

### 注意事项

- **TIM3 被库独占**：库用 TIM3 做 1MHz 自由计数（不产生中断，不占中断向量）。
  若以后要在 CubeMX 里启用 TIM3，请先把 `UltraSound.h` 里的 `US_TIM` / `US_TIM_CLK_ENABLE`
  换成其它空闲的通用定时器。
- **引脚由库自己配置**：初始化时库会重新配置 PA2/PA3，不依赖 `MX_GPIO_Init`；
  `.ioc` 中 PA2 已同步为 `GPIO_Input`（原为 `GPXTI2`）。
- 除发 TRIG 脉冲的 12 us 忙等外，全程不阻塞 CPU，与 TIM2（电机 PWM）、TIM4（舵机 PWM）无冲突。

## 编译

工程文件：`MDK-ARM/JGB37_520_and_HYSRF05.uvprojx`

命令行编译：

```powershell
Start-Process 'D:\Keil_v5\UV4\UV4.exe' -ArgumentList '-b','<工程绝对路径>\MDK-ARM\JGB37_520_and_HYSRF05.uvprojx','-j0','-o','<工程绝对路径>\MDK-ARM\build.log' -Wait -PassThru
```

`exitCode = 0` 表示 0 Error / 0 Warning。
