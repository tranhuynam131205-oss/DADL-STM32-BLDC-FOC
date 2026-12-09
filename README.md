# DADL — STM32 BLDC Motor Controller (Field-Oriented Control)

Field-oriented control (FOC) of a 3-phase BLDC motor on an **STM32F103**, with a magnetic
encoder (AS5600), a 3-phase gate driver (DRV8313) and an on-board LCD interface for tuning
the controller without a PC.

Course project (đồ án môn học) — firmware + PCB design + MATLAB analysis.
**Author:** Trần Huy Nam ([@tranhuynam131205-oss](https://github.com/tranhuynam131205-oss))

![3D render of the controller board](docs/board_3d.png)

---

## Summary / Tóm tắt

| | |
|---|---|
| **Goal** | Closed-loop speed and position control of a BLDC motor with FOC |
| **MCU** | STM32F103 (Blue Pill) |
| **Power stage** | DRV8313, 3 half-bridges, complementary PWM |
| **Feedback** | AS5600 magnetic encoder, 12-bit, I²C |
| **UI** | LCD1602 over I²C + 4 buttons (menu, set Kp/Ki/Kd, pole pairs, KV, V_bus) |
| **Result** | Measured step response 3 V → 50 rad/s, steady-state ripple ±0.5 rad/s at 1 ms sampling |

## What it does

- **FOC with SVPWM** — Clarke/Park transforms, two current loops, `Ud/Uq` control.
- **Two control modes** — `MODE_VELOCITY` and `MODE_POSITION`, selected at runtime.
- **One reusable PID** used for both the speed loop (°/s) and the position loop (°);
  includes dead-band and integral clamping (`Mydrivers/Src/PID.c`).
- **State machine UI** — `OFF → START → WARN → MENU → SETTING → SETTING_EDIT → CONFIG → RUN`,
  buttons with debouncing, settings edited on the LCD and applied live.
- **Sensor direction handled in software** — `sensor_dir = ±1.0f` when the encoder is
  mounted the other way round, instead of rewiring.

## Results (measured, not simulated)

![Step response: 3 V Uq step, measured speed](csv/step_response_rad.png)

Top: measured speed (blue) vs. reference (dashed) for a 3 V `Uq` step; bottom: the applied
`Uq`. Sampled at `dt = 1 ms`. The speed settles at 50 rad/s with ≈ ±0.5 rad/s ripple — the
residual oscillation comes from the encoder resolution and the discrete current loop.

More: `csv/plant_G_step.png` (identified plant, open loop), `csv/pid_3V_response.png`
(closed loop), `csv/motor_data_rad.csv` (raw measurements).

## Hardware

| Block | Part | Notes |
|---|---|---|
| MCU | STM32F103C8 (Blue Pill) | CubeMX project: `DADL.ioc` |
| Gate driver | DRV8313 | 3 half-bridges, up to 2.5 A |
| Encoder | AS5600 | 12-bit magnetic, I²C |
| Display | LCD1602 + PCF8574 I²C backpack | menu + live values |
| Input | 4 push buttons | `SW1..SW4`, software debounce |

PCB designed in KiCad: [`Hardware/Hardware_dadl`](Hardware/Hardware_dadl) — schematic,
board and project files. Silkscreen top view: `docs/board_top.png`.

## Firmware architecture

```
Core/Src/main.c   state machine, settings, button handling, LCD screens
Mydrivers/
  FOC.c/h         transforms, SVPWM duty computation, speed/position loops
  PID.c/h         generic PID (Kp, Ki, Kd, dead-band, integral clamp)
  DRV8313.c/h     3-phase driver + PWM
  AS5600.c/h      angle reading over I²C
  LCD1602_I2C.c/h display driver + menu helpers
Drivers/          STM32F1 HAL + CMSIS (vendor)
MDK-ARM/          Keil MDK project (DADL.uvprojx)
csv/              MATLAB scripts + measurement data + plots
```

## Build

- **Keil MDK (Windows):** open `MDK-ARM/DADL.uvprojx` → Build.
- **STM32CubeMX:** open `DADL.ioc` to inspect or change the peripheral configuration.

## Repository notes

- The written report is **not** included in this repository.
- Build outputs (`*.axf`, `*.hex`, `*.lnp`, …), KiCad backups and `Drivers/CMSIS/{Lib,DSP,NN}`
  (unused, ~48 MB) are excluded via `.gitignore`.

## License

MIT — see [LICENSE](LICENSE).
