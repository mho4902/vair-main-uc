# vair-main-uc

This is a student project to build an electric scooter.

This repository holds the firmware for the scooter's main microcontroller (STM32C092).
The main µC handles most of the communication in the system, for example talking to
the VESC motor controller over CAN.

## Features

- **VESC CAN communication** with the motor controller and the BMS: status
  broadcasts, ESC values and fault codes, BMS state of charge, CAN error monitoring.
- **Two drive modes**, switched with the user button or a CAN command. Switching only
  works at standstill with the throttle released.
  - **REGULAR:** normal riding.
  - **GLIDE:** the motor holds the speed you push the scooter to, and never makes it
    faster by itself.
- **Overall speed limit of 25 km/h** in both modes, enforced by the VESC through its
  temporary limits.
- **Console output** on the ST-LINK virtual COM port (115200 8N1): a status line
  every 10 s, plus a full printout on every button press.

## Documentation

| Document | Content |
|---|---|
| [doc/drive-modes.md](doc/drive-modes.md) | how REGULAR and GLIDE work, mode switching, console output, tuning |
| [doc/can-interface.md](doc/can-interface.md) | CAN IDs, the drive mode command and status frames, VESC frames used |
| [doc/vesc-setup.md](doc/vesc-setup.md) | required VESC Tool settings |

## Hardware

| Part | Details |
|---|---|
| Main µC | NUCLEO-C092RC (STM32C092RC, Cortex-M0+) |
| CAN | FDCAN1 on PD0 (RX) / PD1 (TX), transceiver standby on PD2, 500 kbit/s |
| Motor controller | VESC, firmware 7.00, CAN ID 104 |
| Battery | VESC BMS, CAN ID 3 |

## Build and flash

You need STM32CubeCLT, installed at `/opt/st/stm32cubeclt_1.22.0`, with its CMake,
Ninja and `arm-none-eabi-gcc` on the `PATH`.

```bash
cmake --preset Debug            # configure (once)
cmake --build --preset Debug    # build -> build/Debug/first-stm.elf
STM32_Programmer_CLI -c port=SWD -w build/Debug/first-stm.elf -v -rst   # flash
```

In VS Code, the tasks **Build** and **Flash** in `.vscode/tasks.json` run the same
commands.

On WSL2, the ST-LINK must first be attached from an admin PowerShell:
`usbipd attach --wsl --hardware-id 0483:3752 --auto-attach`.

## Code layout

| File | Content |
|---|---|
| `Core/Src/main.c` | start-up, main loop, button, console output |
| `Core/Src/vesc_can.c`, `Core/Inc/vesc_can.h` | VESC CAN protocol: filters, RX ring buffer, decoding, commands |
| `Core/Src/drive_mode.c`, `Core/Inc/drive_mode.h` | drive modes and speed limit; tuning `#define`s in the header |

## License

The project code (e.g. `Core/Src/vesc_can.c`, `Core/Src/drive_mode.c`, their headers and the user code
sections of the CubeMX-generated files) is licensed under the [MIT License](LICENSE).

Third-party components keep their own licenses:

| Component | License | Copyright |
|---|---|---|
| `Drivers/STM32C0xx_HAL_Driver` | BSD-3-Clause ([LICENSE.txt](Drivers/STM32C0xx_HAL_Driver/LICENSE.txt)) | STMicroelectronics |
| `Drivers/BSP/STM32C0xx_Nucleo` | BSD-3-Clause ([LICENSE.txt](Drivers/BSP/STM32C0xx_Nucleo/LICENSE.txt)) | STMicroelectronics |
| `Drivers/CMSIS` | Apache-2.0 ([LICENSE.txt](Drivers/CMSIS/LICENSE.txt)) | Arm Limited / STMicroelectronics |
| `startup_stm32c092xx.s`, `STM32C092xx_FLASH.ld`, `Core/Src/system_stm32c0xx.c`, `Core/Src/syscalls.c`, `Core/Src/sysmem.c` and other CubeMX-generated code | BSD-3-Clause | STMicroelectronics |

The VESC CAN code is an independent implementation of the publicly documented
VESC CAN protocol and contains no code from the GPL-licensed VESC firmware.
