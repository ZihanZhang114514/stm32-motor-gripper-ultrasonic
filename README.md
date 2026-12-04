# Main_program

**语言 / Language:** 中文 | [English](README.en.md)

基于 STM32F103C8T6 + HAL 库的项目：JGB37-520 编码器电机 + 抓夹舵机 + HY-SRF05 超声波测距。

- 工具链：Keil MDK（ARMCC V5.06 / AC5）
- 系统时钟：HSE 8MHz × PLL9 = 72MHz
- CubeMX 工程：`Main_program.ioc`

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
    // 参数顺序: TRIG引脚, TRIG所在GPIO组, ECHO引脚, ECHO所在GPIO组
    uint32_t d = UltraSound_get_dis(GPIO_PIN_3, GPIOA,
                                    GPIO_PIN_2, GPIOA); // 非阻塞，立即返回，单位 mm
    if (d != ULTRASOUND_INVALID_DISTANCE) // 0 = 还没测到 / 本次无效
    {
        // 用 d 做避障 / 测距逻辑
    }
    // ... 电机 / 舵机 / 串口照常处理，不受测距影响 ...
}
```

首次调用会自动初始化（启动 TIM3），无需手动 `UltraSound_init()`；TRIG/ECHO 引脚每次调用时传入。

### 原理与行为

- `UltraSound_get_dis()` 每次调用立即返回，内部状态机后台完成：
  `发 TRIG → 等 ECHO 上升沿 → 量高电平宽度 → 换算成 mm`。
- 声速按 340 m/s 计，`距离 mm = 脉宽 us × 17 / 100`，分辨率 0.17 mm。
- 有效量程 20 ~ 4500 mm；无回波（50 ms 超时）、超量程、盲区一律返回 `0`。
- 两次测距自动间隔 ≥ 60 ms，防止上一次回波串扰。
- 返回值始终是“最近一次已完成”的结果；正在测量时返回上一次的值。

### 可调参数（`UltraSound.h` 顶部）

| 宏                                    | 默认      | 说明             |
| ------------------------------------- | --------- | ---------------- |
| `US_TIM`                              | TIM3      | 1MHz 时基定时器  |
| `US_TRIG_PULSE_US`                    | 12        | TRIG 高电平宽度  |
| `US_ECHO_TIMEOUT_MS`                  | 50        | 单次测距超时     |
| `US_MIN_INTERVAL_MS`                  | 60        | 两次测距最小间隔 |
| `US_MIN_VALID_MM` / `US_MAX_VALID_MM` | 20 / 4500 | 有效量程         |

### 注意事项

- **TIM3 被库独占**：库用 TIM3 做 1MHz 自由计数（不产生中断，不占中断向量）。
  若以后要在 CubeMX 里启用 TIM3，请先把 `UltraSound.h` 里的 `US_TIM` / `US_TIM_CLK_ENABLE`
  换成其它空闲的通用定时器。
- **引脚由库按调用参数配置**：每次发 TRIG 前库会按传入的 TRIG/ECHO 引脚参数
  重新配置对应 GPIO，不依赖 `MX_GPIO_Init`。
- 除发 TRIG 脉冲的 12 us 忙等外，全程不阻塞 CPU，与 TIM2（电机 PWM）、TIM4（舵机 PWM）无冲突。

## 超声波避障 `UOA()` 优化记录

本次修改针对 `MDK-ARM/Ultrasound_obstacle_avoidance.c` 中的避障函数 `UOA()`，
并配套在超声波库中新增了一个结果就绪查询接口。

### 修改前的问题

1. **误用非阻塞测距库**：`UltraSound_get_dis()` 是「每次只推进一步」的状态机，必须
   高频轮询同一个传感器才能完成一次测距。原代码每个传感器只调用一次、中间还
   `HAL_Delay(1000)`，回波（微秒级）早就错过，四个距离永远返回 `0`。
2. **无效值当成障碍**：无回波时库返回 `ULTRASOUND_INVALID_DISTANCE`（0），而
   `0 < shortest_dis` 恒为真，导致「没读数 = 有障碍」，车一直右移。
3. **阻塞延时卡死主循环**：一次 `UOA()` 内 3~4 个 `HAL_Delay(1000)`，期间串口命令、
   舵机动作全部无法响应。
4. **测了没用**：`left_dis` / `right_dis` 从不参与决策；四个 flag 从未被读取。
5. **阈值过小**：`shortest_dis = 100`（10cm）基本是贴脸才反应。

### 修改内容

| 文件                                      | 改动                                           |
| ----------------------------------------- | ---------------------------------------------- |
| `Core/Src/UltraSound.c`                   | 新增结果就绪标志 + `UltraSound_result_ready()` |
| `Core/Inc/UltraSound.h`                   | 声明 `UltraSound_result_ready()`               |
| `MDK-ARM/Ultrasound_obstacle_avoidance.c` | `UOA()` 重写为非阻塞轮询状态机，修正决策逻辑   |

### 新增接口 `UltraSound_result_ready()`

```c
uint8_t UltraSound_result_ready(uint32_t *out_mm);
```

- 返回 `1`：本次测量已完成，`*out_mm` 是**当前这个传感器**的距离（mm）。
- 返回 `0`：本次测量还没结束，`*out_mm` 不变。
- 每个完成结果只报告一次，读取后即清除，供多传感器轮询时正确归属。

用法：先调 `UltraSound_get_dis(...)` 驱动状态机，再调 `UltraSound_result_ready(&d)` 判断
「当前传感器」是否测完。

### 新的 `UOA()` 工作方式

- 改为**非阻塞状态机**，按「左 → 左前 → 右前 → 右 → 决策」顺序轮询，每次调用立即返回，
  不再阻塞主循环（一个完整周期约 250~400 ms）。
- 决策前先过滤无效值（`!= ULTRASOUND_INVALID_DISTANCE`）。
- 死路处理：前方两侧都被挡时，用左右距离选更空旷一侧平移；左右都无读数则后退。
- 方向映射保持不变：左前有障碍 → 右移（`Direction_control(5)`），右前有障碍 → 左移（`4`）。

### 调参

`shortest_dis`（避障触发距离）已改为 `200`（20cm），可按实际车宽 / 车速调整：

```c
uint32_t shortest_dis = 200;  // 避障触发距离(mm)
```

## 编译

工程文件：`MDK-ARM/Main_program.uvprojx`

命令行编译：

```powershell
Start-Process 'D:\Keil_v5\UV4\UV4.exe' -ArgumentList '-b','<工程绝对路径>\MDK-ARM\Main_program.uvprojx','-j0','-o','<工程绝对路径>\MDK-ARM\build.log' -Wait -PassThru
```

`exitCode = 0` 表示 0 Error / 0 Warning。
