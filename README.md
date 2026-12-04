# Custom Programmable Bench PSU (Firmware & Hardware)

![PCB 3D Render](hardware/pcb-3d.png)

Firmware, resident UART bootloader, calibration utilities, and EasyEDA Pro hardware design for an STM32F103-based programmable CV/CC bench power supply.

## Architecture

- **MCU**: STM32F103 (`STM32F103xx_FLASH.ld`, CMake + STM32CubeMX HAL)
- **DAC**: MCP4728 I2C DAC for voltage (`VSET`) and current limit (`ISET`) control (`Core/Src/mcp4728.c`)
- **ADC**: STM32 ADC voltage/current readback (`Core/Src/adc.c`)
- **UI**: TM1640 7-segment display (`Core/Src/tm1640.c`) and rotary encoder (`Core/Src/encoder.c`)
- **Remote Interface**: Optically isolated UART command interface for runtime control, firmware updates, and per-unit calibration
- **Control & Calibration**:
  - Resident 8 KiB UART bootloader (`bootloader/`, `bootloader/psu_flash.py`)
  - Dual-slot Flash calibration storage (`0x0800F800` / `0x0800FC00`) with sequence numbers and CRC32 (`Core/Src/calibration.c`, see [CALIBRATION.md](CALIBRATION.md))
  - Outer slow CV/CC correction loop trimming calibrated DAC codes against ADC readback while preserving analog CV/CC regulation

## Repository Layout

- `Core/`, `Drivers/`, `cmake/`, `CMakeLists.txt` — Main STM32F103 application firmware
- `bootloader/` — Resident 8 KiB UART bootloader and host flasher (`psu_flash.py`)
- `hardware/` — EasyEDA Pro hardware design files:
  - [hardware/schematic.pdf](hardware/schematic.pdf) — Full schematic PDF
  - [hardware/custom-psu.epro2](hardware/custom-psu.epro2) — EasyEDA Pro project archive
  - [hardware/bom.xlsx](hardware/bom.xlsx) — Bill of Materials
  - [hardware/pcb-3d.png](hardware/pcb-3d.png) — 3D PCB render
- `CALIBRATION.md`, `tools_calibration*.py` — Per-unit calibration protocol and Python host tools

## Building

Requires `cmake`, `ninja`, and `arm-none-eabi-gcc`:

```bash
cmake --preset Debug
cmake --build --preset Debug
```

The build generates a relocated application binary (`adda_test.bin`) intended to run after the 8 KiB bootloader. See [bootloader/README.md](bootloader/README.md) for UART flashing instructions and [CALIBRATION.md](CALIBRATION.md) for per-unit calibration.
