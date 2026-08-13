# PSU isolated-UART bootloader

Memory map:

- `0x08000000..0x08001FFF`: resident bootloader (8 KiB reserved)
- `0x08002000..0x0800F7FF`: application (54 KiB maximum)
- `0x0800F800..0x0800FFFF`: redundant per-unit calibration (preserved)

The bootloader asserts PB14/PB15 low before accepting commands, so both power
control nodes remain clamped during an update. It accepts CRC32-framed packets
only at 9600 8N1. Erase and write commands are range checked and cannot modify
the bootloader or calibration pages.

## Build

```bash
cmake -S firmware/adda_test/bootloader -B firmware/adda_test/bootloader/build \
  -G Ninja \
  -DCMAKE_C_COMPILER=arm-none-eabi-gcc \
  -DCMAKE_ASM_COMPILER=arm-none-eabi-gcc
cmake --build firmware/adda_test/bootloader/build

cmake --preset Release -S firmware/adda_test
cmake --build firmware/adda_test/build/Release
```

## First installation

The first installation still uses SWD because BOOT0 is tied low. Program both
images without mass erase after calibration exists:

```bash
# bootloader at its linked address 0x08000000
firmware/adda_test/bootloader/build/psu_bootloader.bin
# application at its linked address 0x08002000
firmware/adda_test/build/Release/adda_test.bin
```

Subsequent updates use the CH340 port:

```bash
python3 -m pip install pyserial
python3 firmware/adda_test/bootloader/psu_flash.py --port /dev/ttyUSB0 \
  firmware/adda_test/build/Release/adda_test.bin
```

The uploader sends `FWUPDATE` to the running application. If an update was
interrupted and the application is invalid, the bootloader waits indefinitely;
repeat with `--no-enter`.

## Automatic telemetry

The application emits a CRC16-protected 12-byte binary measurement frame every
50 ms (20 Hz) at 9600 baud from boot. It contains only sequence, calibrated
voltage/current, output/CC/fault status, and CRC. USART RX is interrupt-backed;
telemetry preempts lower-priority ASCII responses, which use the remaining gaps.
