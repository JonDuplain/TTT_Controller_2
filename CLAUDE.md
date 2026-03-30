# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

STM32F767ZIT6 (Nucleo-144) controlling up to 5 BLDC motors via VESC ESCs over CAN bus. Currently implements single-motor PIDF position control; the architecture is designed for expansion to a 5-joint robotic arm.

## Building

The primary build tool is **STM32CubeIDE** (Eclipse-based). Open `TTT_Controller/TTT_Controller.ioc` in CubeIDE to regenerate HAL init code; open the `.cproject` to build the full project.

Command-line build from `TTT_Controller/Debug/`:
```bash
make all        # build .elf
make clean      # clean artifacts
```

Compiler: `arm-none-eabi-gcc 13.3.rel1`, Cortex-M7, hard FP (`-mfpu=fpv5-d16 -mfloat-abi=hard`), `-O0 -std=gnu11`.

**After adding a new `.c` file**, CubeIDE must perform a build (or index refresh) to regenerate `Debug/Core/Src/subdir.mk`. Until then the file will not be compiled. The subdir.mk is auto-generated — never edit it manually.

## Adding new source files

Place application `.c` files in `Core/Src/` and headers in `Core/Inc/`. CubeIDE will pick them up on the next build. Do **not** add them to `subdir.mk` directly.

## CubeMX / code preservation

`TTT_Controller.ioc` drives CubeMX code generation. When CubeMX regenerates `main.c`, `stm32f7xx_it.c`, `stm32f7xx_hal_msp.c`, and `main.h`, it **overwrites everything outside** `/* USER CODE BEGIN … */` / `/* USER CODE END … */` blocks. All application logic must live inside those guards or in separate files (`vesc_can.c`, `pidf.c`, etc.).

## Architecture

```
main.c              — 1 kHz PIDF loop, UART command parser, HAL callbacks
vesc_can.c/.h       — VESC CAN protocol: filter setup, STATUS_5 RX, SET_CURRENT TX
pidf.c/.h           — Position PIDF controller (derivative-on-measurement, anti-windup)
motor_commander.py  — Host-side serial REPL for sending commands over ST-Link virtual COM
```

### Data flow

1. VESC sends **CAN_PACKET_STATUS_5** (ID `0x1B01` extended, 100 Hz) → `CAN1_RX0_IRQHandler` → `VESC_CAN_RxCallback` → updates `s_tach` (volatile int32).
2. Main loop at **1 kHz** (`HAL_GetTick()` delta): reads `VESC_CAN_GetPositionDeg()`, subtracts home offset, runs `PIDF_Update()`, calls `VESC_CAN_SetCurrent()` which sends **CAN_PACKET_SET_CURRENT** (ID `0x0101` extended).
3. USART3 (115200, interrupt-driven, 1-byte-at-a-time): `HAL_UART_RxCpltCallback` builds a line buffer; the main loop calls `parse_command()` when `g_cmd_ready` is set.
4. Status lines (`S pos=… tgt=… err=… tach=…`) are sent at **10 Hz** via blocking `HAL_UART_Transmit`.

### PIDF units

- Setpoint/position: **degrees** (float)
- Output: **milliamps** (int32, clamped to `±MAX_CURRENT_MA`)
- `kp` units: mA/° — start at 50, tune up
- `kf` (gravity feedforward): `kf * cos(position_rad)` — leave at 0 until arm is assembled

### VESC CAN extended-ID format

```
TX: (packet_id << 8) | controller_id   (29-bit extended frame)
RX filter: exact match on STATUS_5 from VESC_CTRL_ID = 1
```

`MOTOR_POLE_PAIRS` and `VESC_CTRL_ID` are the only two values in `vesc_can.h` that must match physical hardware.

### Tachometer → degrees

```c
degrees = tach_value * (360.0f / (MOTOR_POLE_PAIRS * 6.0f))
```
Flipsky 6374 (14 poles, 7 pairs) → ~8.57 °/tick. Position is relative to the home offset captured by the `H` command.

## Serial protocol (host ↔ STM32)

| Command | Action |
|---------|--------|
| `P <deg>` | Move to absolute position |
| `H` | Zero position at current location |
| `E` | Emergency stop (zero current) |
| `R` | Resume from estop |
| `G <kp> <ki> <kd> <kf>` | Update PIDF gains live |
| `S` | Immediate status line |

Python script: `motor_commander.py` — auto-detects ST-Link COM port, accepts bare numbers as `P` commands.

## VESC Tool setup required

Before the firmware will receive position data:
- *App Settings → General → Controller ID* = `1` (matches `VESC_CTRL_ID`)
- *App Settings → General → CAN Status Messages* → **Status 5** enabled at ≥ 100 Hz

## Planned expansion (not yet implemented)

The build system references `arm_controller.c` and `encoder_as5600.c` (future files). The `.ioc` header maps future joints:
- J1: AS5600 on I2C1 (PB8/PB9)
- J4: AS5600 on I2C2 (PB10/PB11)
- J5: AS5600 on I2C3 (PA8/PC9)
- J2/J3: VESC STATUS_5 hall encoders (same pattern as current single-motor implementation)

I2C peripheral init functions (`MX_I2C1/2/3_Init`) already exist in `main.c` USER CODE but are not yet called.
