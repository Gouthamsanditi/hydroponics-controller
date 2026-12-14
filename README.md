# hydroponics-controller

Firmware for an **Arduino UNO R3** that watches the nutrient tank of a small
NFT hydroponics setup (NFT = nutrient film technique: a thin stream of
nutrient water flows past the plant roots).

Every 2 seconds it measures **pH**, **EC** (how much fertiliser is dissolved)
and **water temperature**. It shows them on a 16x2 LCD, sounds a buzzer when a
value leaves its safe range, and streams every reading as CSV over USB.
Automatic dosing with four peristaltic pumps (Phase 2) is fully written and
tested, but ships switched **off** behind a single flag.

**Why:** plants in hydroponics die within days if pH or nutrient strength
drifts. Cheap sensors are noisy and interfere with each other, so the hard
part is getting readings you can trust, and making sure a pump can never run
away. Most of this code is about that.

![Phase 1 wiring: Arduino UNO, pH board, TDS board, DS18B20, LCD and buzzer on a breadboard](docs/phase1-wiring.svg)

The full design and wiring write-up is in
[`docs/architecture-and-wiring.pdf`](docs/architecture-and-wiring.pdf).

---

## Sample output

The LCD:

```
pH 6.12 EC 1.45
 23.4°C OK
```

The CSV stream over USB (one line every 2 s):

```
timestamp_ms,temp_c,ph_volts,ph,ec_ms,status
124000,23.44,2.512,6.07,1.452,OK
126000,25.00,2.513,6.06,1.449,TEMP_ERR
```

`status` is `OK` or a list such as `PH_HIGH|EC_LOW`. If the temperature probe
fails, the last good temperature (or 25 °C) is used and the LCD shows `?`.

The one-command check (`tools/build_all.sh`), no board needed:

```
== 1. Shared headers ==
   ok        sensor_math.h
   ok        median_sampler.h
== 2. Compile for arduino:avr:uno (--warnings all) ==
   ok        01_hardware_smoke_test           flash  14%  RAM  11%  (our warnings: 0)
   ok        02_i2c_scanner_and_calibration   flash  68%  RAM  40%  (our warnings: 0)
   ok        03_hydroponics_main              flash  54%  RAM  45%  (our warnings: 0)
== 3. Laptop logic tests ==
   ok        90 checks, 0 failed

ALL CHECKS PASSED
```

---

## Features

- **Trustworthy readings.** Each sensor takes 30 samples and keeps the
  **median** (the middle value after sorting), so spikes from pumps or
  relays are ignored. EC is corrected to 25 °C.
- **No sensor cross-talk.** The EC board pushes an AC signal into the water
  that disturbs the pH probe. The firmware powers the EC board from a pin and
  switches it off while pH is read. In testing this cut pH noise to about a
  third.
- **Alarms that don't flicker.** An alarm needs 3 bad readings in a row to
  start, and 3 readings back inside the limit by a small margin
  (hysteresis) to clear.
- **Broken-wire detection.** A reading stuck at 0 or 1023, an impossible pH,
  or a missing temperature probe is reported as a sensor error, not as data.
- **Never blocks.** The 2-second cycle is a timed state machine. There is no
  `delay()` in the main loop, and a watchdog resets the board if it ever
  freezes for 4 s.
- **Guided calibration.** Sketch 02 walks you through two-point pH and
  one-point EC calibration and prints lines you paste into `calibration.h`.
- **Safe dosing (Phase 2, off by default):**
  - relays are set OFF *before* their pins become outputs, so a pump can't
    pulse at power-on;
  - 5 minutes of mixing time after power-on and after every dose;
  - EC is fixed before pH; pH Up cannot follow pH Down within 30 minutes;
  - no pump runs longer than 10 s, and a separate guard cuts every relay at
    10.5 s;
  - each pump has a daily mL cap, saved to EEPROM (memory that survives
    power-off) *before* the pump starts, so a reset can't grant a fresh
    allowance;
  - 3 invalid readings in a row latch a **FAULT** that stops all pumps until
    a person resets it.
- **Tested off the board.** The maths, alarm and dosing rules live in
  plain header files, so 90 checks run on a normal computer.

---

## Hardware

| Part | Pin |
|---|---|
| Arduino UNO R3 | – |
| pH-4502C board + pH probe | A0 |
| Analog TDS/EC board V1.0 + probe (power from D9) | A1, D9 |
| DS18B20 waterproof temperature probe, 4.7 kΩ pull-up | D2 |
| 16x2 LCD with I2C backpack (PCF8574) | A4 (SDA), A5 (SCL) |
| 5 V active buzzer | D8 |
| Phase 2: 4-channel active-LOW relay board + 12 V peristaltic pumps | D4–D7 |

---

## How to run it

**1. Install the toolchain** (exact versions this project is tested with):

```bash
brew install arduino-cli      # or see arduino.github.io/arduino-cli
tools/setup.sh                # AVR core 1.8.8, OneWire 2.3.8,
                              # DallasTemperature 4.0.6, LiquidCrystal I2C 1.1.2
```

**2. Check everything without a board:**

```bash
tools/build_all.sh
```

**3. Flash the three sketches in order** (use a USB cable that carries data,
not a charge-only one):

```bash
tools/flash.sh 01_hardware_smoke_test           # board, USB and buzzer work
tools/monitor.sh

tools/flash.sh 02_i2c_scanner_and_calibration   # finds the LCD, calibrates the probes
tools/monitor.sh

tools/flash.sh 03_hydroponics_main              # the real firmware
tools/monitor.sh "" logs/run1.csv               # watch and save to a file
```

**4. Calibrate** with sketch 02 running:

- pH: probe in pH 6.86 buffer, type `6`; rinse; probe in pH 4.01 buffer,
  type `4`.
- EC: both probes in 1413 µS/cm solution, type `e`.
- Paste the printed lines into `03_hydroponics_main/calibration.h`.

Tip: calibrate with the laptop **on battery**. A charger leaks a little mains
hum onto the USB ground, and the pH probe picks it up (noise jumped from
about 15 to over 400 in testing).

**Keyboard commands** in the main firmware: `s` status · `m` mute 30 min ·
`b` test beep · `r` reset a dosing fault · `h` help.

All settings (pins, timing, alarm limits, the `DOSING_ENABLED` switch) are in
[`03_hydroponics_main/config.h`](03_hydroponics_main/config.h). Measured
numbers go in
[`03_hydroponics_main/calibration.h`](03_hydroponics_main/calibration.h),
which ships with uncalibrated placeholders.

---

## How one 2-second cycle works

| Time in cycle | Action |
|---|---|
| 0 ms | read the temperature the probe measured during the last cycle |
| 0–150 ms | EC board already off; 30 pH samples, 5 ms apart, keep the median |
| 150 ms | EC board on |
| 1150–1300 ms | 30 EC samples, keep the median; EC board off again |
| 1300 ms | compute pH and EC, update alarms, LCD and CSV |

---

## Project layout

```
01_hardware_smoke_test/          proves board, USB and buzzer work
02_i2c_scanner_and_calibration/  finds the LCD address, measures calibration values
03_hydroponics_main/             the firmware
  config.h, calibration.h          settings you edit
  sensors.*  alerts.*  display.*   measurement cycle, alarms, LCD
  console.*  dosing.*              CSV + commands, Phase 2 pumps
  *_logic.h, sensor_math.h,        pure logic, tested on a computer
  median_sampler.h
tests/test_logic.cpp             90 checks (maths, alarms, dosing safety)
tools/                           setup, build_all, flash, monitor, find_port
docs/                            wiring diagram and design write-up
```

## Tech stack

C++11 on an ATmega328P (Arduino UNO R3) · arduino-cli · OneWire,
DallasTemperature and LiquidCrystal I2C libraries · plain C++ host tests ·
Bash tooling.

## License

[MIT](LICENSE)
