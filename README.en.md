# STM32 Motor, Gripper, and Ultrasonic Control

**Language:** [中文](README.md) | English

based on STM32F103C8T6 + HAL Library items:JGB37-520 Encoder motor + Grip servo + HY-SRF05 Ultrasonic ranging.

- Toolchain:Keil MDK（ARMCC V5.06 / AC5）
- System clock:HSE 8MHz × PLL9 = 72MHz
- CubeMX project:`Main_program.ioc`

## Pin assignment

| Function          | pin                 | illustrate                 |
| ------------- | -------------------- | -------------------- |
| motor PWM      | PA0（TIM2_CH1）      | JGB37-520 speed regulation       |
| Motor direction AIN1 | PB5                  | Directional control             |
| Motor direction AIN2 | PB6                  | Directional control             |
| Motor enable STBY | PB11                 | High level enable driver board     |
| Grip servo PWM  | PB9（TIM4_CH4）      | Servo control             |
| serial port          | PA9 / PA10（USART1） | 115200               |
| LED           | PC13                 | Open drain output, low level lights up |
| ultrasound TRIG   | PA3                  | output                 |
| ultrasound ECHO   | PA2                  | enter                 |

## Ultrasonic ranging library `UltraSound`

Encapsulated from csbcs Project, non-blocking design, just call a function in the main loop.

| document                    | effect                                |
| ----------------------- | ----------------------------------- |
| `Core/Inc/UltraSound.h` | interface + pin / timer / Adjustable macros such as measuring range |
| `Core/Src/UltraSound.c` | Non-blocking state machine implementation                    |

### use

1. Using distance measurement `.c` in the file `#include "UltraSound.h"`（`main.c` Already added).
2. Call directly in the main loop:

```c
while (1)
{
    // Parameter order: TRIGpin, TRIGlocationGPIOGroup, ECHOpin, ECHOlocationGPIOGroup
    uint32_t d = UltraSound_get_dis(GPIO_PIN_3, GPIOA,
                                    GPIO_PIN_2, GPIOA); // Non-blocking, immediate return, unit mm
    if (d != ULTRASOUND_INVALID_DISTANCE) // 0 = Haven't measured it yet / Invalid this time
    {
        // use d do obstacle avoidance / ranging logic
    }
    // ... motor / steering gear / The serial port is processed as usual and is not affected by ranging. ...
}
```

The first call will automatically initialize (start TIM3），No manual required `UltraSound_init()`；TRIG/ECHO The pin is passed in every time it is called.

### Principles and Behavior

- `UltraSound_get_dis()` Each call returns immediately and the internal state machine completes in the background:
  `hair TRIG → wait ECHO rising edge → Measure high level width → converted to mm`。
- Speed ​​of sound press 340 m/s count,`distance mm = pulse width us × 17 / 100`，resolution 0.17 mm。
- Effective range 20 ~ 4500 mm；No echo (50 ms Timeout), over-range, and blind zone will all be returned. `0`。
- Automatic interval between two ranging measurements ≥ 60 ms，Prevent crosstalk from the last echo.
- The return value is always“Last completed”The result; returns the last value when measuring.

### Adjustable parameters (`UltraSound.h` top)

| Macro                                    | default      | illustrate             |
| ------------------------------------- | --------- | ---------------- |
| `US_TIM`                              | TIM3      | 1MHz time base timer  |
| `US_TRIG_PULSE_US`                    | 12        | TRIG High level width  |
| `US_ECHO_TIMEOUT_MS`                  | 50        | Single ranging timeout     |
| `US_MIN_INTERVAL_MS`                  | 60        | Minimum interval between two ranging measurements |
| `US_MIN_VALID_MM` / `US_MAX_VALID_MM` | 20 / 4500 | Effective range         |

### Things to note

- **TIM3 Exclusively owned by the library**：Library use TIM3 Do 1MHz Free counting (no interrupts are generated, no interrupt vectors are occupied).
  If you want to be in the future CubeMX enabled in TIM3，Please put it first `UltraSound.h` inside `US_TIM` / `US_TIM_CLK_ENABLE`
  Replace with other idle general timers.
- **Pins are configured by the library per call parameters**：Send every time TRIG The front library will be based on the incoming TRIG/ECHO Pin parameters
  Reconfigure corresponding GPIO，not dependent on `MX_GPIO_Init`。
- Hair removal TRIG pulsed 12 us Except for busy waiting, the whole process is not blocked CPU，and TIM2（motor PWM）、TIM4（steering gear PWM）No conflicts.

## Ultrasonic obstacle avoidance `UOA()` Optimize records

This modification is aimed at `MDK-ARM/Ultrasound_obstacle_avoidance.c` Obstacle avoidance function in `UOA()`，
And a new result-ready query interface has been added to the ultrasonic library.

### Question before modification

1. **Misuse of non-blocking ranging library**：`UltraSound_get_dis()` It is a state machine that "only advances one step at a time" and must
   Only by polling the same sensor at high frequency can a ranging measurement be completed. The original code only calls each sensor once, and calls the
   `HAL_Delay(1000)`，The echo (microsecond level) has long been missed, and the four distances will always return `0`。
2. **Invalid values ​​are treated as obstacles**：Library returns when there is no echo `ULTRASOUND_INVALID_DISTANCE`（0），and
   `0 < shortest_dis` is always true, resulting in "no reading = There is an obstacle" and the car kept moving to the right.
3. **Blocking delay blocks the main loop**：once `UOA()` Inside 3~4 indivual `HAL_Delay(1000)`，During serial port commands,
   All servo movements fail to respond.
4. **Tested to no avail**：`left_dis` / `right_dis` Never participate in decision-making; four flag Never read.
5. **Threshold too small**：`shortest_dis = 100`（10cm）Basically, he reacts only when he is close to his face.

### Modify content

| document                                      | change                                           |
| ----------------------------------------- | ---------------------------------------------- |
| `Core/Src/UltraSound.c`                   | Added result ready flag + `UltraSound_result_ready()` |
| `Core/Inc/UltraSound.h`                   | statement `UltraSound_result_ready()`               |
| `MDK-ARM/Ultrasound_obstacle_avoidance.c` | `UOA()` Rewritten as a non-blocking polling state machine and revised decision logic   |

### New interface `UltraSound_result_ready()`

```c
uint8_t UltraSound_result_ready(uint32_t *out_mm);
```

- return `1`：This measurement has been completed.`*out_mm` yes**This sensor is currently**distance (mm）。
- return `0`：This measurement is not over yet.`*out_mm` constant.
- Each completion result is only reported once and is cleared after being read for correct attribution when polling multiple sensors.

Usage: adjust first `UltraSound_get_dis(...)` Drive state machine and adjust again `UltraSound_result_ready(&d)` judge
「"Current sensor" has been tested.

### new `UOA()` working method

- Change to**non-blocking state machine**，Click "Left → left front → right front → right → Decision" sequential polling, each call returns immediately,
  No longer blocks the main loop (one complete cycle is about 250~400 ms）。
- Filter out invalid values ​​before making decisions (`!= ULTRASOUND_INVALID_DISTANCE`）。
- Dealing with dead ends: When both sides of the front are blocked, use the left and right distance to choose the more open side to translate; if there are no readings on the left and right, move back.
- Orientation mapping remains the same: there is an obstacle in the left front → Shift right (`Direction_control(5)`），There is an obstacle in the right front → Shift left (`4`）。

### Adjust parameters

`shortest_dis`（Obstacle avoidance trigger distance) has been changed to `200`（20cm），Can be based on actual vehicle width / Vehicle speed adjustment:

```c
uint32_t shortest_dis = 200;  // Obstacle avoidance trigger distance(mm)
```

## compile

Project files:`MDK-ARM/Main_program.uvprojx`

Command line compilation:

```powershell
Start-Process 'D:\Keil_v5\UV4\UV4.exe' -ArgumentList '-b','<Project absolute path>\MDK-ARM\Main_program.uvprojx','-j0','-o','<Project absolute path>\MDK-ARM\build.log' -Wait -PassThru
```

`exitCode = 0` express 0 Error / 0 Warning。
