# STM32 Motor, Gripper, and Ultrasonic Control

**Language:** [中文](README.md) | English

An STM32F103C8T6 HAL project controlling JGB37-520 encoder motors, a gripper servo, and HY-SRF05 ultrasonic sensors.

- Toolchain: Keil MDK, ARMCC 5.06 (AC5)
- System clock: 8 MHz HSE × PLL9 = 72 MHz
- CubeMX configuration: `Main_program.ioc`

## Pin assignment

| Function | Pin | Description |
| --- | --- | --- |
| Motor PWM | PA0 (TIM2_CH1) | JGB37-520 speed control |
| Motor direction AIN1 / AIN2 | PB5 / PB6 | Direction control |
| Motor driver STBY | PB11 | High enables the driver |
| Gripper servo PWM | PB9 (TIM4_CH4) | Servo control |
| UART | PA9 / PA10 (USART1) | 115200 baud |
| LED | PC13 | Open drain, active low |
| Ultrasonic TRIG / ECHO | PA3 / PA2 | Output / input |

## `UltraSound` ranging library

The nonblocking HY-SRF05 driver lives in `Core/Inc/UltraSound.h` and `Core/Src/UltraSound.c`. Include the header and poll it from the main loop:

```c
while (1)
{
    uint32_t distance_mm = UltraSound_get_dis(GPIO_PIN_3, GPIOA,
                                               GPIO_PIN_2, GPIOA);
    if (distance_mm != ULTRASOUND_INVALID_DISTANCE)
    {
        // Use the latest valid distance for obstacle avoidance.
    }
    // Continue handling motors, servos, and UART.
}
```

The first call initializes TIM3 automatically. Each call advances the state machine and returns immediately, apart from the 12 µs TRIG pulse. The driver sends TRIG, waits for ECHO, measures its high pulse, and converts the duration to millimeters. During a measurement it returns the most recently completed reading.

The conversion uses a sound speed of 340 m/s: `distance_mm = pulse_width_us × 17 / 100`. Valid readings are 20–4500 mm. A missing echo, timeout, blind-zone reading, or out-of-range result returns `ULTRASOUND_INVALID_DISTANCE` (`0`). Measurements are separated by at least 60 ms.

| Macro | Default | Purpose |
| --- | --- | --- |
| `US_TIM` | TIM3 | 1 MHz timebase |
| `US_TRIG_PULSE_US` | 12 | TRIG pulse width |
| `US_ECHO_TIMEOUT_MS` | 50 | Echo timeout |
| `US_MIN_INTERVAL_MS` | 60 | Minimum interval between measurements |
| `US_MIN_VALID_MM` / `US_MAX_VALID_MM` | 20 / 4500 | Valid distance range |

The library owns TIM3. To use TIM3 elsewhere, change `US_TIM` and `US_TIM_CLK_ENABLE` in `UltraSound.h` to an unused general-purpose timer. TRIG and ECHO GPIOs are configured from each call's arguments. TIM2 motor PWM and TIM4 servo PWM are unaffected.

## Nonblocking obstacle avoidance: `UOA()`

`MDK-ARM/Ultrasound_obstacle_avoidance.c` polls left, front-left, front-right, and right sensors before deciding how to move. Each call returns immediately; a full scan takes about 250–400 ms. Invalid readings are excluded from distance comparisons.

The earlier implementation polled each sensor only once and inserted one-second delays. This missed microsecond-scale echoes and blocked UART and servo handling. It also treated the invalid value `0` as an obstacle. The current implementation uses `UltraSound_result_ready()` to associate each result with the sensor being polled:

```c
uint8_t UltraSound_result_ready(uint32_t *out_mm);
```

Call `UltraSound_get_dis(...)` to advance the measurement, then `UltraSound_result_ready(&distance_mm)` to check for a new result. A return value of `1` means a result is ready; each result is reported once. A return value of `0` means no new result is available and `*out_mm` is unchanged.

When both front directions are blocked, `UOA()` moves toward the side with more space; if neither side has a valid reading, it reverses. A front-left obstacle causes a right shift (`Direction_control(5)`), and a front-right obstacle causes a left shift (`Direction_control(4)`). The trigger threshold is `shortest_dis = 200` mm and can be adjusted for vehicle width and speed.

## Build

Open `MDK-ARM/Main_program.uvprojx` in Keil MDK, or build from PowerShell:

```powershell
Start-Process 'D:\Keil_v5\UV4\UV4.exe' -ArgumentList '-b','<absolute-project-path>\MDK-ARM\Main_program.uvprojx','-j0','-o','<absolute-project-path>\MDK-ARM\build.log' -Wait -PassThru
```

An exit code of `0` indicates a successful build.
