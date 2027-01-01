# AGENTS.md — Index for AI coding tools

This repository is a C library for programming **GOcontroll Moduline controllers**.
It supports two build flavours sharing the same public API:

| Define              | Target                                  | Threading        | CAN backend     |
|---------------------|-----------------------------------------|------------------|-----------------|
| `GOCONTROLL_LINUX`  | Moduline L4 / Moduline M1 (IMX8 ARM64)| POSIX pthreads   | SocketCAN       |
| `GOCONTROLL_S1`     | Moduline S1 (STM32H5)                   | FreeRTOS / CMSIS | STM32 FDCAN HAL |

Pick exactly **one** of these defines per build. Never both.

> **Naming note:** the S1 platform is selected by the build define
> `GOCONTROLL_STM` and its STM32 subtree lives under `code/stm/` (both
> formerly `GOCONTROLL_IOT` / `code/iot/`). Identifiers name the MCU family
> (STM); all prose in this repo refers to the product as **S1**.

Top-level layout:

```
code/        Public C library — board, communication, modules, XCP, S1 subtree
examples/    Self-contained main()s, one per topic (Linux only at present)
```

---

## Hard rules — violate these and code will misbehave

1. **`GO_board_get_hardware_version()` must be the first call** in `main()`, before
   any LED, module, or communication API. It populates `hardwareConfig` (module
   count, LED controller type, ADC type) which every other layer reads.
   See `code/GO_board.h:218` and any `examples/**/main*.c`.

2. **`GO_communication_modules_initialize(slot)` must run before
   `GO_module_*_set_module_slot(slot)`.** The initialise call populates
   `hardwareConfig.moduleOccupancy`; `set_module_slot` reads that data to verify
   the correct module type is physically present. Reversing the order produces a
   **"contested slot"** error at runtime.
   See `examples/input_module_6ch/input_module_6ch.c:32`.

3. **Sensor supply (`*_configure_supply`) must be set before `*_configuration()`.**
   Supply state is included in the first SPI configuration frame; configuring
   supplies after `*_configuration()` will not reach the module until the next
   reconfiguration.
   See `examples/input_module_6ch/input_module_6ch.c:108`.

4. **Channel config (`*_configure_channel`) must come before `*_configuration()`.**
   `*_configuration()` is the single commit that ships the gathered config to
   the module over SPI.

5. **Don't mix 6ch/10ch input macros.** Use `INPUTPULLUP6CH_*` and
   `INPUTPULLDOWN6CH_*` for the 6-channel module; `INPUTPULLUP10CH_*` /
   `INPUTPULLDOWN10CH_*` for the 10-channel module. The numeric values overlap
   but mean different resistor values, so silently picking the wrong macro
   gives a wrong but plausible reading.
   See `code/modules/GO_module_input.h:64-74`.

6. **The ADC thread must be started before reading supply voltages or the CPU
   temperature.** Call `GO_board_controller_power_start_adc_thread(sample_time_ms)`
   first; otherwise `GO_board_controller_power_voltage()` returns 0 mV and
   `GO_board_controller_info_get_cpu_temperature()` returns 0 °C. Both are served
   from the same cache because the S1 has a single ADC handle (`hadc1`) that is
   reconfigured per channel — the thread is its only owner. Never convert an ADC
   channel from another task or the model step: that reconfigures `hadc1`
   underneath an in-flight conversion.
   See `code/GO_board.h:150`.

   Note that the S1 has **two** temperatures and they are not interchangeable:
   `GO_board_controller_info_get_cpu_temperature()` is the STM32H573 die (needs the
   ADC thread; runs above ambient by the MCU's own dissipation), while
   `GO_board_controller_info_get_temperature()` is the **board** temperature from the
   on-board IMU (needs the ControllerInfo task, rule 7). For "how warm is the
   controller" use the board temperature; the die sensor is a thermal-headroom
   signal. On Linux both return the CPU thermal zone.

7. **`GO_board_controller_info_task_start()` must run before the scheduler starts.**
   It creates the 10 Hz IMU task. On Linux this means before the application
   loop; on S1 this means before `osKernelStart()`.
   See `code/GO_board.h:226`.

8. **Module communication window: 10 ms ≤ period ≤ 400 ms.**
   - **Minimum 10 ms** between successive `*_receive_values()` /
     `*_send_values()` calls per module. Anything faster overdrives the
     module SPI bus and produces dropped/garbled frames.
   - **Maximum 400 ms** for *output modules* (output 6ch, output 10ch,
     bridge). The module runs its own communication-loss watchdog: it
     disables all outputs as a fail-safe once **600 ms** pass without a
     valid frame. 400 ms is the recommended ceiling, not the threshold —
     it leaves margin for jitter. This means a stalled or paused
     application loop will silently drop loads from the system.
     The threshold lives in the shared module firmware layer
     (`SharedModules/Src/ModuleCommunication.c`, `failureCounter > 600`,
     incremented once per 1 ms task tick) and is identical in every module
     firmware, not only in the output modules.
   - Canonical period is **10 ms** (`usleep(10000)` on Linux,
     `osDelay(10)` on S1). Use 1 ms only for low-latency CAN RX polling
     in dedicated tasks — never as the module loop.

9. **MQTT setup order:** `sub_register` → `configure` → `subscribe` → `enable(true)`.
   Subscriptions must be registered before `enable(true)` so the network thread
   sees the buffers when it connects.
   See `code/GO_communication_mqtt.h:11`.

10. **CAN ISR-safety:** `GO_communication_can_bus_off_recovery`,
    `can_busload_count_frame`, and `GO_communication_can_rx_push` are designed
    to be called from FDCAN HAL ISR callbacks (S1 only). Anything else
    must run from task context.
    See `code/GO_communication_can.h:121,154,190`.

    **CAN FD (S1 only, since 2026-11-30, not tested on a bus):** a bus is initialised with
    `GO_communication_can_fd_initialize(hfdcan, nominal, data, autort)` *instead of*
    `GO_communication_can_initialize`; it then sends and receives both classic and FD frames.
    FD frames are a `struct canfd_frame` (length in bytes, up to 64): fill one from the RX
    header with `GO_communication_can_fd_pack_header` (ISR-safe, as is
    `GO_communication_can_fd_rx_push`), send one with `GO_communication_can_fd_send` (task
    context; -2 = the 3-frame TX FIFO is full). The buffer handed to `HAL_FDCAN_GetRxMessage`
    must hold 64 bytes on **every** bus, FD or not: the HAL copies what the DLC says.
    `can_busload_count_frame` counts classic frames only. Linux has no CAN FD API here.

11. **ESP frames are queued, not paced by the caller (S1 only):**
    `GO_communication_esp.c::SendFrame()` returns immediately. A frame offered
    while the previous one is still on the UART waits in a TX queue
    (`ESPIF_TX_QUEUE_BYTES`, 2048 bytes) and is sent from the TX-complete
    interrupt, in the order offered. So `set_modem_config` + `enable_lte` +
    `set_mqtt_config` + `enable_mqtt` directly after each other all reach the
    ESP.

    `GO_communication_mqtt_publish()` / `GO_communication_esp_mqtt_publish()` may be
    called from **more than one task** (since December 2026): the frame is put
    together in the TX queue under the TX lock (PRIMASK), not in a shared buffer. Before
    that, a task that pre-empted another one in the middle of a publish overwrote the
    static frame buffer, and a topic went out with the other task's payload under a
    valid CRC. Topic and payload must not change during the call. The one-time setup
    calls `set_modem_config` and `set_mqtt_config` still build their frame in a static
    buffer: call them from one task (start-up).

    Until November 2026 the second and later frames were **silently dropped**;
    that is what kept the Simulink MQTT Broker block from ever starting the
    modem and the MQTT client. A frame is now only lost when the queue is full,
    i.e. when the application keeps offering frames faster than 115200 baud
    carries them (a 512-byte publish takes about 45 ms).
    `GO_communication_esp_tx_dropped()` counts those and must stay 0.

12. **The application must define `osThreadId_t model_step_thread`.** The
    controller-info task (started unconditionally by
    `GO_board_controller_info_task_start()` — see rule 7) reports the
    application's main task stack high-water mark through the global
    `extern osThreadId_t model_step_thread;` declared in `GO_board.c`. Because
    the info task always runs on S1, **every** application that links this
    build must define this symbol or the link fails with
    `undefined reference to model_step_thread`. Assign it the handle of your
    main model/application task for meaningful stack telemetry, or set it to
    `NULL` when there is no single model task (the field then reflects the
    info task itself — cosmetic only).
    See `code/GO_board.c:242`.

13. **A module is reset exactly ONCE during `GO_communication_modules_initialize`.**
    The reset (assert→release of the module's reset line) must be issued a single
    time, **before** the bootloader-escape retry loop — never inside it. A module's
    bootloader opens a short window after one reset and leaves it only on a *clean*
    escape command; a corrupt or failed escape keeps the module in the bootloader,
    so the handshake can simply be retried. Re-asserting reset on every retry
    iteration instead throws the module back into the bootloader and fights its own
    boot timing, which **intermittently prevents detection**: typically one slot's
    module never registers (all its channels read 0) while an identical module in
    another slot — one that happened to succeed on the first try — works fine.
    The retry loop must retry only the escape handshake, not the reset.
    See `code/GO_communication_modules.c` (`GO_communication_modules_initialize`).

14. **S1 module SPI (`hspi1`) needs BOTH `MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE`
    (AFCNTR=1) AND `NSSPMode = SPI_NSS_PULSE_DISABLE`.** With the CubeMX defaults
    (`..._DISABLE` / `..._ENABLE`) the STM32H5 SPI emits a **spurious clock edge at each
    `SPE` enable** (verified on a logic analyzer: a stray SCK pulse right after CS-assert,
    ~8 µs before the real burst — with AFCNTR=0 the peripheral releases SCK to GPIO
    between transfers). That single extra clock advances the module (slave) by one bit
    the STM32 DMA never captures, so **every module frame is read back shifted left by
    1 bit** — e.g. the bootloader signature `9,45,9` reads as `18,18,90`, module id
    `20,20,2` as `40,40,4`. Detection then fails for **every** module with a misleading
    **"contested slot"** error and nothing comes up, while the modules and wiring are
    perfectly fine. **Both settings are required and must be changed together**: with
    AFCNTR=1 but NSSP still enabled the frame is still shifted (a *different* offset,
    e.g. reads `1,1,43,2,...`); NSSP disabled alone (AFCNTR=0) does nothing. SPI clock
    speed and clock phase (CPHA/CPOL) are irrelevant — ruled out on the analyzer. Do
    not revert either one.
    See `code/stm/Core/Src/spi.c` (`MX_SPI1_Init`).

15. **A module is configured EXACTLY ONCE — never in a retry loop, never again at
    runtime.** `*_configuration()` is a single commit, and repeating it breaks the
    module's SPI synchronisation: measured result on a 6-channel output module was
    `errorCode = 0x30000000` (`INIT_FAILURE | NOT_COMMUNICATING`) with `supply` and
    `temperature` frozen at their last valid values. The Linux/Simulink reference
    (`GOcontroll_Linux_3_0.c`) configures each module once, at startup, and afterwards only
    calls `*_send_values()` / `*_receive_values()`. Easy to violate by accident: a helper
    that both *builds* and *uploads* the configuration, called just before an upload retry
    loop, ships the full burst up to six times within a few milliseconds. Keep build and
    upload separate. The corollary: there is no configuration-based recovery path — if a
    module stops answering mid-run, keep sending values (its own watchdog puts outputs in a
    safe state and the exchange resumes by itself). Never re-reset and re-configure a
    powered, running output module: a warm reset cannot return it to its bootloader, so the
    re-detect fails forever *and* drops the load.
    See `examples/output_module_6ch_s1/output_module_6ch_s1.md`.

16. **`GO_communication_modules_send_spi()` confirms nothing — do not treat a 0 return as
    proof of delivery.** It is transmit-only: no response, no checksum check. The return
    value means "the DMA clocked bytes out". Everything that ships configuration through it
    therefore reports success even when the module never received or applied anything,
    which is precisely the question you need answered when a module communicates perfectly
    but drives nothing. Where delivery matters, use `send_receive_spi()` instead: it clocks
    in what the module presents on MISO in the *same* SPI window (identical on the wire —
    SCK/MOSI/CS unchanged; only the master reads along), so a checksum-valid response proves
    the module was alive and correctly framed at that moment. The configuration paths are
    transmit-only, so verify delivery indirectly instead: a module that answers
    `send_values()` with a header-valid frame while `dutyCycle[]` stays 0 for a commanded
    channel was never configured. Note that a suspected non-delivery must not be turned
    into a retry of the upload — see rule 15.
    See `code/modules/GO_module_output.c` (`GO_module_output_configuration`).

17. **Check the return value of every `*_configure_channel()` / `*_configure_frequency()`
    call.** They validate their arguments **first** and return `-EINVAL` *without writing
    `configuration[]`*. So a single out-of-range parameter leaves that channel with function
    nibble 0 — a **floating output** — while `*_configuration()` afterwards happily ships
    the half-built configuration and returns 0. The only trace is one `err()` line, which is
    easy to miss in a busy RTT log, and the end result is indistinguishable from a hardware
    fault: the module communicates perfectly and drives nothing.
    The classic trigger is `currentMax > CURRENTMAXMAX` (4000). Note that the Linux
    reference application programs **4500** on real hardware by writing
    `outputModule.currentMax[ch]` directly and never calling the validating helper — so if
    you need a limit above the library's cap, configure the function with a passing value
    and set the field directly afterwards, and only when the module's rating allows it.
    See `examples/output_module_6ch_s1/output_module_6ch_s1.c` (`build_config`).

18. **`GO_memory_emulation_initialize()` must run once in `main()`, before any
    `GO_memory_emulation_read()`/`_write()` and before `osKernelStart()`.** On the S1 it
    selects the active flash page and creates the lock; without it every read finds
    nothing and every write goes to address 0, so every stored value silently returns to
    its default at each start (found 2026-12-19). On Linux it creates the storage
    directories. See `code/GO_memory.h`.

19. **Loadcell module: poll at a FIXED period, and treat `-EBADMSG` as "no reading yet".**
    The module firmware (`Module-Loadcell` 0.0.1) refreshes its data frame only when it
    can predict the next frame: after three successive intervals within 3 ms of their
    mean, 5 ms before the next one is due. Until then, and after an irregular gap, it
    repeats its previous frame — after power-up its module-information frame, which
    `GO_module_loadcell_receive_values()` refuses with `-EBADMSG` (decoded as data it
    reads channel 1 = 17105428). Use `osDelayUntil()` on S1. `value[]` is in the unit
    `FullScale` was given in, truncated to a whole number; `LOADCELLSENSITIVITY_RAW` is a
    division by zero in that firmware. Until December 2026 the driver sent module-type
    byte 15 where the firmware expects 14, so configuration and tare never reached the
    module. Not run on hardware on an S1.
    See `examples/loadcell_module_s1/loadcell_module_s1.md`.

20. **Set the application version with `GO_controller_info_set_model_version()`, once at
    start-up.** It is the one call for every controller. On the S1 the ESP reads the
    version and shows it over Bluetooth. On a Linux controller the call also writes
    `/usr/mem-sim/MODEL_MAJOR`, `MODEL_FEATURE` and `MODEL_FIX` (one number per file),
    where go-bt and go-web-ui read the version of the running application.
    `GO_board_get_hardware_version()` (rule 1) removes those files when an application
    starts, so an application that sets no version shows none instead of the version of
    the one before: do not write these files yourself. Each part is 0-255. See
    `code/GO_controller_info.h`.

---

## Where to look

The source-of-truth lives in:

- File-level doc-blocks at the top of each `code/**/*.h` header.
- Function-level Doxygen blocks above each prototype.
- Inline comments in the canonical examples — especially
  `examples/input_module_6ch/input_module_6ch.c` (the most rigorous one;
  it documents the required initialisation order and rationale verbatim).
- `examples/output_module_6ch_s1/output_module_6ch_s1.{c,md}` — the canonical **S1**
  output-module bring-up procedure: the exact order, the settle delays, how to verify
  that a configuration actually reached the module, and the diagnosis table for
  "communicates fine but drives nothing". Read this before touching module output code
  on an S1.
- `examples/loadcell_module_s1/loadcell_module_s1.{c,md}` — the loadcell module on an
  S1: bring-up order, the frames as the module firmware reads them, what a reading
  means, and what is not confirmed on hardware (the example has not run on a module).
- `examples/examples.md` — one-line description per example.

---

## Common pitfalls

- **"Contested slot at runtime"** → `set_module_slot` was called before
  `GO_communication_modules_initialize`. See rule 2.
- **All voltages read 0 mV, or the CPU temperature reads 0 °C** → ADC thread not
  started. See rule 6.
- **CPU temperature reads plausible but wrong** (tens of degrees off, tracks nothing)
  → the temperature sensor was sampled with a short acquisition window. It needs
  `ADC_SAMPLETIME_640CYCLES_5` at the S1's 62.5 MHz ADC clock; anything shorter
  under-samples the high-impedance internal channel and still returns a believable
  number. See `readCpuTemperature()` in `code/GO_board.c`.
- **Board temperature (S1) sits near 25 °C and barely moves** → the IMU temperature
  was converted at 256 LSB/°C while the fitted part is an LSM6DS3 (WHO_AM_I `0x69`),
  which is 16 LSB/°C. A 16× scale error keeps every reading in a believable range —
  a 60 °C board reports ~27 °C. `AccInit()` resolves the scale from WHO_AM_I and logs
  it over RTT (`[IMU] WHO_AM_I 0x.., temperature .. LSB/degC`); check that line before
  trusting the value. Only `0x69`, `0x6A`, `0x6B` and `0x6C` are known — an unrecognised
  part yields 0 °C rather than a guess.
- **Board temperature (S1) stays at exactly 0 °C while accelerometer and gyro work** →
  the fitted IMU has a WHO_AM_I that `AccInit()` does not know. Not every S1 carries an
  LSM6DS3: boards fitted with an ASM330LHH (`0x6B`, 256 LSB/°C) read 0 °C until `0x6B`
  was added. Find the part (BOM or RTT line) and add its WHO_AM_I with the temperature
  sensitivity from its datasheet.
- **First read returns zeros** → `*_configure_channel` ran after `*_configuration()`.
  See rule 4.
- **Output module suddenly disables all outputs** → application loop period
  exceeded 600 ms; the module's own watchdog dropped to fail-safe. See rule 8.
- **CAN bus stops after one bus-off** → recovery only happens when
  `GO_communication_can_bus_off_recovery` is wired into the
  `HAL_FDCAN_ErrorStatusCallback` (S1). See rule 10.
- **A loadcell channel reads 17105428, or a weight that never changes** → the module
  is not (yet) sending data frames: it answers with its module-information frame or
  repeats its last frame because the polling period is not steady. Check the return
  value of `GO_module_loadcell_receive_values()` (`-EBADMSG`) and the loop timing. See
  rule 19.
- **A loadcell module ignores its configuration and its tare** → a CodeBase from
  before December 2026 (module-type byte 15 instead of 14). See rule 19.
- **Link error `undefined reference to GO_module_loadcell_*` on S1** → a `make/s1.mk`
  from before December 2026, which did not compile `GO_module_loadcell.c`.
- **Frames to the ESP go missing** (publishes that never arrive) →
  `GO_communication_esp_tx_dropped()` is not 0: the application offers
  frames faster than the UART carries them and the TX queue is full. See
  rule 11.
- **Link error `undefined reference to model_step_thread`** → the
  application did not define the `osThreadId_t model_step_thread` global
  that the controller-info task reads. See rule 12.
- **One module never detected (all its channels read 0) while an identical
  module in another slot works** → the reset was issued *inside* the
  bootloader-escape retry loop (resetting the module up to 5×) instead of once
  before it. See rule 13.
- **An output module communicates perfectly — valid frames, plausible temperature and
  supply, `errorCode = 0` — but no output ever switches** (`dutyCycle[]` reads 0 while a
  non-zero value is commanded). In order of likelihood:
  0. A `*_configure_channel()` call was **rejected** and its return value ignored, so that
     channel's function nibble is still 0 (floating). Look for a lone `err()` line about a
     parameter being "out of range" — `currentMax > 4000` is the usual one — and log the
     `configuration[]` bytes: a half bridge at frequency nibble 4 must read `0x24`, and
     anything with a high nibble of 0 was never configured. See rule 17.
  1. The configuration never reached the module. A transmit-only `cfg == 0` proves
     nothing — see rule 16 for how to establish this from the `send_values()` feedback
     instead of assuming it.
  2. The configuration was uploaded more than once, which desynchronised the module's SPI.
     See rule 15.
  3. The frequency nibble is a value the module firmware does not know. The CodeBase
     frequency table is off by one against the SPI spec (spec: `1 = 200 Hz` … `6 = 10 kHz`;
     there is no 100 Hz and `OUTPUTFREQ_6CH_10KHZ = 7` is out of range), so the macro names
     are not documentation. Use nibble **4** — the value the working Linux application
     programs for every channel: `configuration[ch] = 4 | (func << 4)`.
  4. The configuration landed in the gap where the module was still starting its own
     application (it needs ~300 ms after detection, not the 3 ms `initialize()` waits).
  5. Only then suspect the load, wiring or the module's power rail — and check `supply`,
     which the module measures itself.
  Full procedure and diagnosis table:
  `examples/output_module_6ch_s1/output_module_6ch_s1.md`.
- **A module reports `errorCode = 0x30000000` (`INIT_FAILURE | NOT_COMMUNICATING`) with
  `supply`/`temperature` frozen** → the configuration was uploaded repeatedly. See rule 15.
- **`send_values()` decodes plausible-looking but wrong values** (temperature/current/duty
  from the wrong bytes) → the response header was not validated, so an echo or the answer to
  a previous transaction passed as feedback on its checksum alone. Expected V2 header for
  the 6-channel output module: `[slot, 43, 2, 22, 4, 1]`.
- **ALL modules fail detection with "contested slot"; RTT frame dumps show the
  bootloader response shifted left by 1 bit** (signature `9,45,9` reads as
  `18,18,90`, ids doubled) → the STM32H5 SPI emits a spurious clock edge at each
  `SPE` enable because `MasterKeepIOState` is `DISABLE`. Set it to `ENABLE`
  (AFCNTR=1). The modules/wiring are fine; changing SPI speed/phase/NSSP does
  nothing. See rule 14. To diagnose: build with `-DDEBUG=1` so
  `GO_communication_modules_initialize` dumps the raw `dataRxBoot`/`dataRxFirm`
  frames, and/or scope SCK/MISO/MOSI/CS — a healthy 61-byte transfer is exactly
  488 clock pulses with no stray edge near CS-assert.

---

## Conventions when generating code for this repo

- Use the canonical 10 ms loop with a cycle counter for sub-rate work
  (`if (++cycle >= PRINT_INTERVAL_CYCLES) { cycle = 0; ... }`). See any example.
- Always register a shutdown callback via `GO_board_exit_program(callback)` on
  Linux. The callback should turn outputs off and stop background threads.
- Module instances are static `_inputModule` / `_outputModule` / `_bridgeModule` /
  `_loadcellModule` structs at file scope — do not allocate on the stack inside `main()`.
- For new examples, mirror the file-level doc-block style in
  `examples/input_module_6ch/input_module_6ch.c` (purpose, configuration table,
  initialisation order, "this example demonstrates").
- Do **not** add header-only docstrings that duplicate `examples/examples.md`.
  Cross-link instead.
