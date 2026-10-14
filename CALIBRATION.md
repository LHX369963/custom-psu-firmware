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

## Runtime slow correction

Slow correction is enabled at boot. The existing analog CV/CC loops still
regulate the output; this outer loop adjusts the calibrated DAC codes to reduce
the difference between the user's target and the calibrated ADC readback.
It does not establish accuracy beyond the existing ADC calibration.

Every ten 50 ms measurements form a fresh 500 ms averaging window. At most
one DAC code is changed per window: voltage in CV, or current in CC as reported
by the hardware status input. A current deficit in CV and a voltage deficit in
CC are not correction errors. An ambiguous CV state near the current limit
pauses correction. The deadband is half the larger calibrated ADC/DAC LSB,
rounded up to mV or mA; each unit therefore uses its own resolution.

Corrections are bounded to 5% of the target, with a 50 mV minimum bound for
voltage. DAC limits also bound correction without storing hidden accumulation.
Targets, OFF, and faults reset correction. CV/CC changes discard the averaging
window. Startup grace, pending faults, voltage-decay settling, zero targets,
and zero feedback pause correction. Background corrections never extend the
protection grace period; protection still uses the live readings.

Correction writes update the MCP4728 volatile registers continuously, without
pulsing either zero clamp or writing EEPROM. If that I2C update fails, the
output is turned off using the existing shutdown/clamp path.

```text
TRIM?
TRIM OFF
TRIM ON
```

`TRIM?` reports enable state, raw-DAC bypass state, and signed voltage/current
corrections in DAC codes. `TRIM OFF` pauses correction while retaining the
current DAC codes; `TRIM ON` resumes using a fresh averaging window. Neither
command writes the DAC, extends protection grace, enables an output that is off,
or clears a fault. These settings are volatile. Raw `SET voltage_code
current_code` suspends correction even when trim is enabled, so calibration
tools retain direct DAC control; normal target/output commands resume the normal
mode. Existing `STATE` and binary telemetry formats are unchanged.

### Validation

The Release application builds to 28,500 bytes. Host C tests use the actual
control functions and both units' measured calibration coefficients. They cover
positive/negative drift, ADC quantization and noise, low voltage, CV/CC
isolation and transitions, zero/OFF, raw bypass, correction/DAC limits,
protection timing, I2C failure, and enabling/disabling correction without a DAC
write or renewed protection grace.

Both units were updated over UART and retained all four original calibration
coefficients. Final bench verification used open outputs, a 1 A current limit,
and each unit's own calibrated ADC readback. Means below use 20 readings per
condition after settling; no external meter was used.

| Unit UID | Target V | Trim disabled mean V | Trim enabled mean V | Voltage correction codes |
|---|---:|---:|---:|---:|
| `066DFF544949877187202455` | 0.100 | 0.09985 | 0.10040 | 0 |
| `066DFF544949877187202455` | 5.000 | 4.98900 | 4.99860 | +1 |
| `066BFF544949877187202554` | 0.100 | 0.11180 | 0.09930 | -2 |
| `066BFF544949877187202554` | 5.000 | 4.99260 | 5.00100 | +1 |

Pausing correction retained the reported DAC corrections and output level;
resuming preserved normal operation. No fault occurred in this final test.
CC correction has host simulation coverage but has not yet been verified with
a physical load. Both outputs were left OFF at 5 V / 1 A, trim enabled, with
normal automatic telemetry restored. Output-capacitor voltage takes time to
decay after OFF.

During the initial test sequence, a VSET followed by another ON command while
already enabled produced transient readbacks of up to 1.394 V and 1.849 V at a
1.000 V target. These unsettled samples are excluded from the correction
comparison. The slow outer loop is not a fix for setpoint-switching overshoot;
that behavior needs a separate oscilloscope investigation of the normal
control-update path and analog regulator.
