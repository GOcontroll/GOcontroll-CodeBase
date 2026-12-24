# GOcontroll Examples

Most examples are self-contained Linux `main()`s that can be built independently.
Directories with an `_s1` suffix are **Moduline S1** (STM32H5 / FreeRTOS) examples: they are
subsystems with an `*_init()` entry point rather than a `main()`, because all module I/O on
S1 must run after `osKernelStart()`.

## Building an example

```bash
make <example_name>        # e.g. make led_blink
```

The output binary is always placed at `build/app`.
Cross-compile for ARM64 by prefixing `CC=aarch64-linux-gnu-gcc`.

S1 examples are not covered by that target. Drop the file into an application unit
directory (see `../make/README.md`), call its `*_init()` from `main()` before
`osKernelStart()`, and build the application as usual.

---

## Directory structure

```
examples/
├── board/
│   ├── led_blink.c
│   └── read_supply_voltages.c
├── communication/
│   ├── can_send.c
│   ├── can_receive.c
│   ├── mqtt_basic.c
│   ├── xcp_basic.c
│   ├── xcp_basic.a2l
│   └── update_xcp_a2l.sh
├── input_module_10ch/
│   ├── input_module_10ch.c
│   ├── input_module_10ch_selftest.c
│   └── input_module_10ch_freq.c
├── input_module_6ch/
│   └── input_module_6ch.c
├── input_module_420ma/
│   └── input_module_420ma.c
├── output_module_6ch/
│   └── output_module_6ch.c
├── output_module_6ch_s1/           # Moduline S1 (FreeRTOS)
│   ├── output_module_6ch_s1.c
│   └── output_module_6ch_s1.md
├── output_module_10ch/
│   └── output_module_10ch.c
├── loadcell_module_s1/             # Moduline S1 (FreeRTOS)
│   ├── loadcell_module_s1.c
│   └── loadcell_module_s1.md
└── bridge_module/
    └── bridge_module.c
```

---

## Examples

### board

#### `led_blink`
Blinks the green status LED on LED slot 1 at 1 Hz (500 ms on / 500 ms off).
Demonstrates the minimal startup sequence: hardware version detection, LED
initialisation, and a clean shutdown handler.

#### `read_supply_voltages`
Reads the K30 (battery) and K15-A/B/C (ignition-switched) supply voltages and
prints them in millivolts once per second. Demonstrates starting the background
ADC thread, polling the voltage cache with `GO_board_controller_power_voltage()`,
and cleanly stopping the ADC thread on shutdown.

---

### communication

#### `can_send`
Sends a CAN frame on CAN bus 1 once per second. Demonstrates opening a CAN
socket, composing a frame, and transmitting it.

#### `can_receive`
Receives CAN frames on CAN bus 1 and prints each frame to the console.
Demonstrates opening a CAN socket and blocking on receive.

#### `mqtt_basic`
Connects to a local MQTT broker, publishes CH1 of a 10-channel input module to
`/gocontroll/sensor/ch1` once per second, and subscribes to
`/gocontroll/cmd/ch1` for incoming commands. Demonstrates MQTT configure,
subscribe, publish, and the status callback.

#### `xcp_basic`
Exposes a set of variables over XCP-on-UDP so they can be measured and
calibrated from a host tool (e.g. CANape). After building, `update_xcp_a2l.sh`
patches the symbol addresses from the ELF into `xcp_basic.a2l` and writes
`xcp_basic_connected.a2l` ready for the host tool.

---

### input_module_10ch

#### `input_module_10ch`
Reads all 10 channels of a 10-channel input module on slot 1 and prints the
measured voltages in millivolts once per second. All channels are configured for
analog mV measurement with a 10 kΩ pull-up and 3.3 kΩ pull-down. Both 5 V
sensor supplies are enabled.

#### `input_module_10ch_selftest`
Hardware self-test for a 10-channel input module on slot 1. Runs three phases
using the on-board pull resistors as a known load (no external wiring required):
pull-up only, pull-down only, and both active. Expected ADC counts are calculated
from the input circuit component values (R51=10kΩ, R52=3.3kΩ, R41=105kΩ,
R42=210kΩ, 3.3V reference). Each channel is checked against the expected range
and reported as PASS or FAIL. Returns exit code 0 on success, 1 on failure.

#### `input_module_10ch_freq`
Reads a frequency signal on CH1 of a 10-channel input module on slot 1 and
prints the measured frequency in Hz once per second. CH1 is configured as
`INPUTFUNC_FREQUENCY` without pull-up or pull-down (externally driven signal).
CH2–CH10 remain configured as analog mV inputs. Both 5 V sensor supplies are
enabled.

---

### input_module_6ch

#### `input_module_6ch`
Reads all 6 channels of a 6-channel input module on slot 1 and prints the measured
voltages in millivolts once per second. Demonstrates the 6-channel-specific
configuration: voltage range selection (5 V / 12 V / 24 V), per-channel analogue
filter depth (ADC averaging), and the three independent 5 V sensor supply outputs.
All channels are configured for analogue mV measurement with a 24 V range, 10 kΩ
pull-up and 3.3 kΩ pull-down. Sensor supply 1 is switched on.

---

### input_module_420ma

#### `input_module_420ma`
Reads all channels of a 4–20 mA input module and prints the measured current in
microamps once per second.

---

### output_module_6ch

#### `output_module_6ch`
Drives a 6-channel output module on slot 2 using two output functions simultaneously.
CH1–CH4 are configured as high-side boolean outputs and cycle on one at a time
(500 ms each). CH5–CH6 are configured as high-side PWM and the duty cycle ramps
continuously from 0 to 100 % and back, at a PWM frequency of 1 kHz. Demonstrates
per-channel current limits, PWM frequency configuration (`GO_module_output_configure_frequency`),
and reading per-channel current feedback and module temperature after each
`GO_module_output_send_values()` call.

---

### output_module_6ch_s1  *(Moduline S1)*

#### `output_module_6ch_s1`
The **canonical S1 bring-up procedure** for an output module, and the reference for anyone
debugging a module that communicates perfectly but drives nothing. Drives CH1/CH2 as a
half-bridge pair (a DC actuator between the two output pins) with a ramping duty cycle that
reverses direction, and logs the five readings that localise a dead output.

Every step is annotated with the failure it prevents: reset+detect exactly once, the settle
delay that keeps the configuration out of the module's application-startup gap, uploading the
configuration **once** and never again, and how to tell from the feedback whether the
configuration actually reached the module — which a transmit-only `configuration() == 0`
cannot tell you.

Read `output_module_6ch_s1.md` alongside it: the procedure table with all timings, the
diagnosis table, and the seven traps (frequency/function tables that are off by one against
the SPI spec, the `peak_current` union, feedback-header validation, firmware-stamp-driven
protocol selection, the S1 SPI `AFCNTR`/`NSSP` requirement, and the practical S1 details —
stack size, bus mutex, module state surviving an MCU reflash).

Implements AGENTS.md rules 2, 4, 8, 13, 14, 15 and 16.

---

### output_module_10ch

#### `output_module_10ch`
Drives a 10-channel output module on slot 2. All 10 channels are configured as
high-side boolean outputs and cycle on one at a time, switching each on for
500 ms before moving to the next.

---

### loadcell_module_s1  *(Moduline S1)*

#### `loadcell_module_s1`
Reads the four channels of a loadcell module on slot 1 every 10 ms and logs them once per
second; other tasks read the last value with `loadcell_module_s1_get()` (which says "no fresh
reading" instead of returning 0) and zero a channel with `loadcell_module_s1_tare()`.
Demonstrates the bring-up order with every return value checked, one configuration upload,
the fixed polling period the module needs before it sends data, and the tare offset.

**Not run on hardware**: it compiles and links in an S1 build and its frames were checked
against the module firmware source. `loadcell_module_s1.md` lists the frames, what a reading
means (the unit of `FullScale` is the unit and resolution of the value), the two driver
corrections of December 2026, and every delay and behaviour that is not confirmed on a module.

Implements AGENTS.md rules 2, 4, 8, 13, 15, 16 and 17.

---

### bridge_module

#### `bridge_module`
Drives a bridge module. Demonstrates configuring and controlling the bridge
output channels.
