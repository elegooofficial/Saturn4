# ELEGOO Saturn 4 Firmware

Firmware source code and IAR project files for the ELEGOO Saturn 4 3D printer. This repository includes application code, MCU support libraries, board-specific code, and the IAR Embedded Workbench project.

## Repository Architecture

The firmware is organized into application logic, printer-specific code, board support, MCU drivers, GUI components, storage support, and the IAR build project.

```text
ELEGOO_3DS008_Project/
├─ app/
│  ├─ Marlin/                 Marlin-derived G-code, motion, planner,
│  │                          stepper, endstop, configuration, and print logic
│  ├─ arduino/                Arduino-style compatibility layer used by
│  │                          the Marlin-derived code
│  ├─ GUI/                    GUI core, widgets, window management,
│  │                          JPEG support, and LCD/touch configuration
│  ├─ DLP/                    DLP-related GPIO and opcode definitions
│  └─ UPDATE/                 Firmware update interfaces
│
├─ user/
│  ├─ Src/                    Firmware entry point and printer-specific logic
│  │                          including DLP control, LCD/touch handling,
│  │                          EEPROM, SPI flash, testing, and print recovery
│  ├─ User/
│  │  ├─ ui/                  Screens and UI logic for printing, settings,
│  │  │                       movement, leveling, Wi-Fi, and tools
│  │  ├─ Multi_language/      UI language resources
│  │  ├─ QRENCODE/            QR-code support
│  │  └─ bmp_pic_src/         UI image resources
│  ├─ bsp/                    Board-support wrappers for ADC, GPIO, GPT,
│  │                          I2C, PWM, SD card, SPI, UART, USB, and timers
│  ├─ hal/                    Hardware abstractions for keys, LEDs,
│  │                          and stepper-related GPIO
│  ├─ board.cpp/.h            Board and debug-console initialization
│  ├─ clock_config.cpp/.h     MCU clock configuration
│  └─ pin_mux.cpp/.h          Pin multiplexing and pad configuration
│
├─ libraries/
│  ├─ CMSIS/                  Arm CMSIS headers and related components
│  ├─ cmsis_drivers/          CMSIS driver implementations
│  ├─ drivers/                NXP i.MX RT1021 peripheral drivers
│  ├─ component/              GPIO, UART, OS abstraction, lists,
│  │                          and silicon-ID components
│  ├─ fatfs/                  FatFs file-system implementation and integration
│  ├─ sdmmc/                  SD/MMC support
│  ├─ usb/                    USB host and mass-storage support
│  ├─ utilities/              Debug console and utility components
│  └─ xip/                    FlexSPI NOR boot and XIP configuration
│
└─ project/
   ├─ IAR_V930/               IAR Embedded Workbench project and settings
   ├─ iar/                    Startup and related IAR support files
   ├─ project.a               Prebuilt static library referenced by the project
   └─ dlp_lib.a               Prebuilt DLP-related static library
```

## Firmware Entry Point

The main firmware entry point is `user/Src/main.cpp`.

At a high level, startup proceeds through the following stages:

1. Initialize the MPU, pins, clocks, debug console, and timing facilities.
2. Initialize UART, GPIO, touch input, ADC, FPGA SPI/DMA, LEDs, the CS1237 interface, LCD, EEPROM, and USB.
3. Initialize the GUI and display the startup screen.
4. Initialize USB host and mass-storage handling.
5. Perform FPGA update and check operations where required.
6. Call the Marlin-derived `setup()` function to restore settings and initialize motion-related components.
7. Start DLP processing and initialize language and print-recovery logic.
8. Enter the main firmware loop.

## Main Firmware Loop

The main loop repeatedly calls the Marlin-derived `loop()` function and polls the USB storage state.

The main responsibilities include:

- Reading and processing G-code commands
- Managing the command queue
- Processing print and bitmap data
- Monitoring the file system
- Executing motion and idle tasks
- Polling print state
- Handling USB storage changes

The Marlin-derived `setup()` and `loop()` implementations are located in `app/Marlin/Marlin_main.cpp`.

## Build Project

- Target device configured in the project: NXP MIMXRT1021xxx5A
- IAR workspace: `project/IAR_V930/dlp_project.eww`
- IAR project: `project/IAR_V930/dlp_project.ewp`
- Configured outputs: `dlp_project.out` and `elegoo_lcd.bin`

The IAR project references the prebuilt static libraries `project/project.a` and `project/dlp_lib.a`.

## Source Reading Guide

1. Start with `user/Src/main.cpp` for hardware initialization and the main loop.
2. Review `user/board.cpp`, `user/clock_config.cpp`, and `user/pin_mux.cpp` for board, clock, and pin configuration.
3. Review `setup()` and `loop()` in `app/Marlin/Marlin_main.cpp` for G-code, motion, and print-state processing.
4. Review `user/Src/mks_dlp_main.h` and `user/Src/mks_dlp_data.h` for DLP and print-data configuration.
5. Review `user/User/ui/draw_ui.h`, `draw_ready_print.h`, and `draw_printing.h` for the connection between the UI and print workflow.
6. Review `project/IAR_V930/dlp_project.ewp` for source files, include paths, build definitions, and static-library dependencies.

## Third-Party Components

This repository contains third-party software, including Marlin-derived code, Arm CMSIS, NXP drivers, FatFs, and GUI-related components. Third-party components remain under their respective licenses and copyright notices.

### Marlin and Arduino attribution

Parts of `app/Marlin/` derive from [Marlin](https://github.com/MarlinFirmware/Marlin).
[Marlin 1.1.8](https://github.com/MarlinFirmware/Marlin/tree/0640bd028215a01ff9a01a46d4dcb859ba208a20/Marlin)
is the closest match among releases 1.1.5 through 1.1.9. The exact fork point is
unknown. The upstream credits apply to inherited material. This firmware also
contains subsequent adaptations for the printer, including its board interfaces,
motion control and print workflow.

- The restored Marlin notices specify GNU GPL version 3 or later
  ([GPLv3 text](LICENSES/GPL-3.0.txt)). See the individual files for additional
  credits and terms, including those for the underlying fonts.
- Files in `app/arduino/` such as [Print.cpp](app/arduino/Print.cpp) specify
  GNU LGPL version 2.1 or later ([LGPLv2.1 text](LICENSES/LGPL-2.1.txt)).
  The restored vector and servo library notices also retain their own terms.
- These license copies apply as specified by the component notices. They do
  not assign a single license to this repository or its prebuilt libraries.

**2026-12-28** — Restored upstream license notices and credits at the ends of
matched source files to preserve existing line numbers. Added the license texts
and this attribution note. These changes leave firmware code and build settings
unchanged.

## Flashing Notice

Verify the printer model, hardware revision, and firmware compatibility before flashing. Incorrect firmware or an interrupted update may make the device unusable. Keep a copy of the official firmware and follow the official recovery procedure when necessary.
