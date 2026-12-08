# Wind Turbine Lead-Acid Battery Charge Regulator (ATtiny45)

Firmware for an **ATtiny45** shunt (dump-load) charge regulator designed to protect a **12 V AGM/gel lead-acid battery** charged by a wind turbine alternator.

Instead of disconnecting the alternator (which can cause dangerous wind turbine overspeed and load-dump voltage spikes), the regulator smoothly shunts excess energy into a resistive dump load using hardware PWM driving a low-side N-channel MOSFET.

## Features

* **Smooth 245 Hz hardware PWM dump-load control** on `PB0` (`OC0A`) using glitch-free Phase-Correct PWM (true 0% and 100% duty cycle).
* **3-stage AGM/gel charging profile**: Bulk → Absorption (14.2 V for 1 h) → Float (13.6 V), with automatic return to Bulk below 12.7 V.
* **Fast emergency overvoltage braking**: Immediately forces 100% dump load if unfiltered voltage reaches 15.0 V.
* **PWM-synchronized ADC filtering**: 10-bit ADC (~27 mV/LSB), 16 samples averaged across one full PWM period to reject switching ripple, plus fixed-point IIR low-pass filtering.
* **Safety & low power**: 1 s hardware watchdog timer, 4.1–4.5 V brown-out detection (`HFUSE = 0xdc`), non-blocking reset indication, and idle sleep between control ticks.
* **Compact footprint**: ~694 bytes Flash (16.9%), 2 bytes SRAM (0.8%) on ATtiny45.

## Hardware Overview

### Pinout (ATtiny45)

| Pin | Function | Direction | Notes |
| --- | --- | --- | --- |
| `PB0` (`OC0A`) | MOSFET gate | Output | Active HIGH; 245.1 Hz PWM drives `Q1` (`R1 = 330 Ω`, `R2 = 22 kΩ`, red load LED `D1` via `R3 = 8.2 kΩ`) |
| `PB1` | Status LED | Output | Active HIGH; drives green LED `D2` via `R4 = 4.7 kΩ` to `GND` |
| `PB4` (`ADC2`) | Battery sense | Analog In | Voltage divider `R5 = 15.0 kΩ` / `R6 = 3.3 kΩ` (`R1`/`R2` in firmware) sensing `VDD` after `D3` (`1N4007`); digital buffer disabled (`DIDR0`) |
| `PB2`, `PB3` | Unused | Input | Internal pull-ups enabled |
| `PB5` | `RESET` | Reset | Standard ISP reset pin |

### Hardware & Calibration Notes

* **Voltage divider & `D3` drop**: Reverse-polarity diode `D3` (`1N4007`) sits between the battery `+` terminal (`K1` pin 1) and `VDD`, where the `LM7805` (`U1`) and the `R5 = 15.0 kΩ` / `R6 = 3.3 kΩ` divider are connected. The firmware defaults to `REF_VOLTAGE = 5.0 V`, `DIODE_DROP = 0.65 V` (typical `1N4007` drop at ~8 mA), `R1 = 15.0 kΩ` (`R5`), and `R2 = 3.3 kΩ` (`R6`). Measure your actual 5 V supply rail, `D3` forward drop, and resistor values under load, then update the constants at the top of `regulator.c` (and `test.c`).
* **MOSFET stage**: The schematic uses `Q1 = IRF540N` with a `330 Ω` series gate resistor (`R1`), `22 kΩ` gate-to-GND pull-down (`R2`) to keep the dump load off during MCU reset, a red dump-load indicator LED (`D1` via `R3 = 8.2 kΩ`), and a `1N4007` freewheeling diode (`D4`) across the dump load. For higher dump-load currents, consider substituting a logic-level N-channel MOSFET (e.g. `IRL540N` / `IRLZ44N`) that is fully enhanced at 5 V `V_GS`.

## How the Algorithm Works

### 1. Timing & Measurement

* Timer0 runs in **Phase-Correct PWM** mode at `F_CPU = 1 MHz` with prescaler `/8`:
  * PWM frequency: `1,000,000 / (8 × 510) = 245.1 Hz` (`4.08 ms` period).
  * `OCR0A = 0` holds `PB0` continuously LOW; `OCR0A = 255` holds `PB0` continuously HIGH.
* Every 16 Timer0 overflows (**65.28 ms**, ~15.3 Hz), the MCU wakes from `SLEEP_MODE_IDLE`, resets the watchdog, and runs one control tick:
  1. Enables the ADC at **125 kHz** (`/8` prescaler, within the 50–200 kHz ATtiny45 spec) and discards the first warm-up conversion.
  2. Takes **16 consecutive 10-bit readings** spaced ~254 µs apart (~4.06 ms total), spanning one full PWM cycle to average out PWM switching ripple, then turns the ADC off before sleeping.
  3. Computes an unfiltered average `adc_raw` (for fast overvoltage detection) and updates a fixed-point IIR low-pass filter (`alpha = 0.25`) to produce `adc_filt`.

### 2. Three-Stage Charging State Machine

| Stage | Target Voltage | ADC Count (5.0 V ref, 0.65 V `D3` drop) | Transition Condition |
| --- | --- | --- | --- |
| **Bulk** | 14.2 V (`V_ABSORPTION`) | 500 (~14.19 V) | Enters **Absorption** after `>= 14.0 V` (`V_ABSORB_HOLD`, ADC 493) for 5 s |
| **Absorption** | 14.2 V (`V_ABSORPTION`) | 500 (~14.19 V) | Enters **Float** after 1 hour spent at `>= 14.0 V`; returns to **Bulk** if `< 12.7 V` (ADC 445) for 60 s |
| **Float** | 13.6 V (`V_FLOAT`) | 478 (~13.59 V) | Returns to **Bulk** if `< 12.7 V` (`V_REBULK`, ADC 445) for 60 s |
| **Emergency** | >= 15.0 V (`V_EMERGENCY`) | 530 (~15.00 V) | Checked on `adc_raw`; immediately forces 100% dump load |

> **Note:** `14.2 V` is chosen as a conservative ceiling safe for both sealed AGM and gel batteries at ~20–25 °C. Adjust `V_ABSORPTION` in `regulator.c` if your battery datasheet specifies another value (e.g. `14.4 V` for AGM).

### 3. PWM Control Law

On each 65.28 ms tick:

* If `adc_raw >= ADC_EMERGENCY` (15.0 V): `pwm_duty` is immediately forced to `255` (100% dump load).
* Otherwise, an **incremental integral controller** updates `pwm_duty`:
  * Computes `err = adc_filt - target_adc`.
  * Applies a **±1 LSB (±27 mV) deadband** to avoid dithering around the setpoint.
  * Outside the deadband, updates `pwm_duty = clamp(pwm_duty + err, 0, 255)` and writes it to `OCR0A`.

Because clamping happens directly on `pwm_duty`, the controller has zero integrator windup, ramps smoothly during gusts or wind lulls, and remains stable against battery internal resistance.

### 4. Status LED (`PB1`, Active HIGH)

| Pattern | Meaning |
| --- | --- |
| 5 fast flashes (~1.3 s) | Startup / MCU reset (non-blocking; regulation is active immediately) |
| Slow blink (~1 s ON / ~1 s OFF) | **Bulk** charging |
| Fast blink (~0.26 s ON / ~0.26 s OFF) | **Absorption** stage |
| Brief pulse (~130 ms) every ~2 s | **Float** stage |
| Solid ON | **Emergency overvoltage** (`>= 15.0 V`) active |

## Building and Uploading

### Prerequisites

* `avr-gcc`, `avr-libc`, `avr-binutils` (`avr-objcopy`, `avr-objdump`, `avr-size`)
* `avrdude`
* `make`
* `gcc` (optional, for the host-side threshold checker `make test`)
* `libsimavr-dev` (optional, for full ATtiny45 firmware simulation via `make sim`)

On Debian/Ubuntu:

```bash
sudo apt install gcc-avr avr-libc binutils-avr avrdude make
# Optional: for simavr firmware simulation
sudo apt install libsimavr-dev
```

### Common Commands

```bash
# Build build/regulator.hex and display Flash/SRAM usage
make

# Verify quantized 10-bit ADC thresholds on the host (compiles & runs test.c)
make test

# Run full ATtiny45 simavr simulation suite (all 5 scenarios, incl. 1-hour charge cycle)
make sim

# Run a single scenario and export CSV telemetry + GTKWave VCD waveform
make sim SIM_ARGS="--scenario closed_loop --csv build/closed_loop.csv --vcd build/closed_loop.vcd"

# Build and upload firmware to ATtiny45 (default programmer: usbasp)
make flash

# Program MCU fuses (only needed once on a fresh chip)
#   LFUSE = 0x62 (1 MHz internal RC via CKDIV8)
#   HFUSE = 0xdc (BODLEVEL = 100 -> 4.1-4.5 V brown-out detection)
make fuses

# Inspect current fuses without modifying them
make read-fuses

# Generate source-annotated disassembly (build/regulator.lss)
make disasm

# Remove build artifacts
make clean

# Show all targets and configurable variables
make help
```

### Overriding Programmer or Fuse Settings

All configuration variables can be overridden on the command line:

```bash
make PROGRAMMER=usbtiny AVRDUDE_PORT=usb BITCLOCK=100 flash
```

| Variable | Default | Description |
| --- | --- | --- |
| `MCU` | `attiny45` | `avr-gcc` target MCU |
| `AVRDUDE_MCU` | `t45` | `avrdude` part ID |
| `F_CPU` | `1000000UL` | CPU clock frequency in Hz |
| `PROGRAMMER` | `usbasp` | `avrdude` programmer type (`-c`) |
| `BITCLOCK` | `200` | ISP bit clock period in µs (`-B`) |
| `AVRDUDE_PORT` | *(empty)* | Optional programmer port (`-P`) |
| `LFUSE` | `0x62` | Low fuse byte |
| `HFUSE` | `0xdc` | High fuse byte |

## Simulation (`simavr`)

`sim/sim_regulator.c` executes the exact compiled `build/regulator.elf` on `simavr`'s `attiny45` core at 1 MHz (5.0 V `VCC`), feeding ADC2 voltages through the `D3` + `R5`/`R6` divider model while monitoring `PB0` (`OC0A` PWM), `PB1` (status LED `D2`), and the watchdog timer:

* `startup` — Verifies the 5 non-blocking reset flashes on `PB1` while PWM regulation is already active on `PB0`.
* `emergency` — Verifies immediate 100% dump load and solid status LED on a `>= 15.0 V` overvoltage spike, followed by smooth ramp-down recovery.
* `charge_cycle` — Runs a full >1-hour virtual Bulk → Absorption (1 h) → Float → Re-bulk cycle in a few seconds, checking stage thresholds, glitch immunity, and LED patterns.
* `ripple_rejection` — Injects a 1.8 Vpp 245.1 Hz square-wave ripple (peaking above 15.0 V) to verify the 16-sample synchronous ADC average cleanly rejects switching ripple.
* `closed_loop` — Couples the firmware to a physical wind-turbine + 12 V AGM battery (`R_ESR = 40 mΩ`) + dump-load (`0.35 Ω`) model across calm wind, steady 22 A charging, 38 A storm gusts, and wind lulls.

### Example Invocations

```bash
# Run all 5 automated verification scenarios
make sim

# List available scenarios and CLI options
make sim SIM_ARGS="--list"
make sim SIM_ARGS="--help"

# Run a single scenario
make sim SIM_ARGS="--scenario charge_cycle"

# Run a single scenario and export CSV telemetry + GTKWave VCD waveform
make sim SIM_ARGS="--scenario closed_loop --csv build/closed_loop.csv --vcd build/closed_loop.vcd"
```

## Project Files

* `regulator.c` — ATtiny45 firmware source.
* `Makefile` — Build, test, simulation, disassembly, fuse, and flash targets.
* `test.c` — Small host utility to inspect quantized ADC counts after editing voltage, diode drop, or divider constants.
* `sim/sim_regulator.c` — `simavr` hardware-in-the-loop testbench and scenario suite.
* `hw/kicad-project/` — KiCad 7 hardware project (schematic `regulator.kicad_sch`, PCB layout `regulator.kicad_pcb`, and project symbol library).
