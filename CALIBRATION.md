# Per-unit calibration

The firmware reserves the final two 1 KiB Flash pages:

- slot A: `0x0800F800`
- slot B: `0x0800FC00`

The application linker region ends at `0x0800F7FF`, so firmware code cannot
overwrite these pages. Saves alternate between the slots. Each record contains
a format version, sequence number and CRC32; an interrupted save leaves the
older slot usable. If neither slot validates, the original bench coefficients
are used.

Four independent linear conversions are stored:

| Channel | X | Y |
|---|---|---|
| `VSET` | MCP4728 voltage DAC code | measured output mV |
| `ISET` | MCP4728 current DAC code | measured limit mA |
| `VREAD` | voltage ADC raw code | externally measured mV |
| `IREAD` | current ADC raw code | externally measured mA |

The record represents `Y = (gain * X + offset) / 1,000,000`. Coefficients are
signed 32-bit integers, while gain must be positive.

## UART commands

```text
CAL?
CAL SET VSET 5879654 -155195000
CAL SET ISET 2116561 -425870519
CAL SET VREAD 11488118 15115267
CAL SET IREAD 2915080 13291512
CAL SAVE
CAL LOAD
CAL DEFAULT
```

For optically isolated UART links, the equivalent short forms reduce the
chance of a corrupted command:

```text
CVS 5879654 -155195000
CIS 2116561 -425870519
CVR 11488118 15115267
CIR 2915080 13291512
```

`CAL SET` changes RAM only. `CAL SAVE` persists all four channels. Every command
that changes or saves calibration first forces the output OFF. `CAL DEFAULT`
also changes RAM only until followed by `CAL SAVE`.

`tools_calibration.py` uses the short forms, retries failed transfers, reads
the coefficients back verbatim, and refuses to save a syntactically valid but
corrupted transfer.

## Multi-unit workflow

Install dependencies once:

```bash
python3 -m pip install pyserial
```

Read or back up one unit:

```bash
python3 tools_calibration.py --port /dev/ttyUSB3 show
python3 tools_calibration.py --port /dev/ttyUSB3 backup unit-001.json
```

Fit a channel from two or more measured points. X is the raw DAC/ADC code and Y
is mV or mA. Without `--apply`, this only prints the coefficients:

```bash
python3 tools_calibration.py --port /dev/ttyUSB3 fit VSET \
  --point 512:2855 --point 2048:11885 --point 4095:23920
```

After checking the fit, install it. `--save` implies apply and writes Flash:

```bash
python3 tools_calibration.py --port /dev/ttyUSB3 fit VSET \
  --point 512:2855 --point 2048:11885 --point 4095:23920 --save
```

Repeat for `ISET`, `VREAD`, and `IREAD`, then back up the completed unit under
its serial/asset number. A backup can be restored to RAM for examination or to
Flash:

```bash
python3 tools_calibration.py --port /dev/ttyUSB3 restore unit-001.json --save
```

Do not mass-erase the MCU when updating firmware, because a mass erase also
erases calibration. Normal page-by-page programming below `0x0800F800` retains
it. Keep the JSON backup for recovery or board replacement.
