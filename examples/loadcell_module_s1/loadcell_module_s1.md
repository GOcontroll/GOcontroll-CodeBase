# Loadcell module on Moduline S1 — bring-up procedure

Companion to `loadcell_module_s1.c`. That file is the executable version of this document.

**Status: not run on hardware.** The example compiles and links in an S1 build
(`make/s1.mk`, arm-none-eabi-gcc 14.2), and the driver was run on a PC against a
transcription of the frame handling of the module firmware. Nobody has run it on a Moduline
S1 with a loadcell module. What that leaves open is listed under
[Not confirmed on hardware](#not-confirmed-on-hardware).

The module firmware this was checked against is `Module-Loadcell` at commit `0fb0c53`
(firmware 0.0.1, hardware ID `20-10-5-1`) with `SharedModules` at `3d6aad7`.

---

## The procedure

| # | Step | Delay after | Why |
|---|------|-------------|-----|
| 1 | `GO_module_loadcell_set_module_type(LOADCELLMODULE)` | — | `configure_channel()` refuses a struct without it. |
| 2 | *(module powers up with the MCU on S1)* | **50 ms** | Do not reset a module that is still booting. |
| 3 | `GO_communication_modules_initialize(slot)` | — | Resets the module **once** and registers its ID and firmware stamp (AGENTS.md rule 13). |
| 4 | `GO_module_loadcell_set_module_slot(slot)` | **300 ms** | Checks the registered ID against `{20, 10, 5}`. The module then starts its own application; `initialize()` waits only 3 ms for that. |
| 5 | `GO_module_loadcell_configure_channel()` × 4 | — | Memory only. Configure all four channels, also the unused ones. |
| 6 | `GO_module_loadcell_configuration()` — **exactly once** | **100 ms** | One transmit-only frame (AGENTS.md rules 15 and 16). |
| 7 | `GO_module_loadcell_receive_values()` every **10 ms**, at a fixed period | — | See [The module needs a steady period](#the-module-needs-a-steady-period). |

Check every return value. A failed step 3 or 4 means every later call returns `-ENODEV` or
talks to another module type, and `value[]` simply stays 0. A rejected step 5 leaves that
channel with sensitivity 0, and step 6 would ship it without complaint.

---

## Frames, checked against the module firmware

All frames are 50 bytes plus one extra byte the controller clocks out. Byte 0 is the slot
number (1-based), byte 1 the length minus one, bytes 2..5 the identifier, byte 49 the
checksum (sum of bytes 0..48).

| Frame | Bytes 2..5 | Payload | Firmware |
|---|---|---|---|
| Configuration | `1, 14, 2, 1` | per channel 5 bytes from byte 6: configuration, sensitivity, reserved, FullScale high, FullScale low | accepted only with exactly these four bytes and byte 0 > 0 |
| Tare | `1, 14, 2, 2` | byte 6: channel **0-based** (0..3); bytes 7..10: offset, int32 little-endian | `zero[byte 6] = offset`; the channel is not range-checked in the module |
| Data request | `2, 14, 3, 1` | none | the module does not look at the identifier of a request |
| Data answer | `2, 14, 3, 1` | bytes 6..21: four int32 little-endian, channel 1 first | prepared 5 ms before the next frame is due |

The configuration byte is `(datarate << 2) | gain`. The module reads bits 1..0 as the gain
(1 = 64×, ±40 mV; 2 = 128×, ±20 mV; 3 = 32× on the B input, ±80 mV; 0 is treated as 128×)
and bit 2 as the rate (set = 10 samples per second, clear = 80). `LOADCELLDATARATE_10` (1)
and `LOADCELLDATARATE_80` (2) give exactly that.

### What was wrong in the driver (corrected December 2026)

1. **Module-type byte 15 instead of 14.** The driver sent `1, 15, 2, 1` for the
   configuration and `1, 15, 2, 2` for the tare. The firmware compares byte 3 with
   `LOADCELLMODULE = 0x0E` (14) and ignores anything else, so **no configuration and no tare
   ever reached a module with this firmware**. Nothing reported it: both frames are
   transmit-only. The data request also carried 15, which the module does not check. All
   three now send 14.
2. **The answer was decoded on its checksum alone.** After power-up the module answers with
   its module-information frame until it has seen a steady polling rate. Decoded as data,
   that frame gives channel 1 = 17105428 (the bytes `20, 10, 5, 1`) and channel 2 = 65536.
   `receive_values()` now requires bytes 2..5 = `2, 14, 3, 1` and returns `-EBADMSG`
   otherwise, with `value[]` untouched.

The tare frame itself was already what the firmware reads: channel 0-based at byte 6, the
offset little-endian in bytes 7..10, index 2. Only its module-type byte was wrong.

---

## What a reading means

The module computes, per channel:

```
value = measured mV * FullScale / (sensitivity * 5 mV) - tare offset
```

truncated to a whole number. `sensitivity` is the rated output in mV/V (1, 2 or 3) and the
5 is the excitation voltage.

- **`FullScale` sets the unit and the resolution.** `200` for a 200 kg cell gives whole
  kilograms; `20000` gives steps of 10 g. It is a `uint16_t`: at most 65535.
- **Do not use `LOADCELLSENSITIVITY_RAW` (0).** In firmware 0.0.1 it is a division by zero,
  not raw ADC counts.
- **`FullScale = 0` reads 0 for ever** (minus the tare offset).
- **The tare offset is absolute and lives in the module's RAM.** To zero a channel, send the
  reading plus the offset sent before; send 0 to remove it. It is gone after a module reset.
- **A reading is as old as the last conversion.** The module converts its four channels one
  after the other and repeats the result in every frame: at 10 samples per second a value
  changes about ten times a second, however fast you poll.

### The module needs a steady period

The firmware refreshes its answer only from a timer that predicts the next frame: once three
successive intervals between frames lie within 3 ms of their mean, it writes the data frame
5 ms before the next frame is due. Consequences:

- The first answers after power-up are the module-information frame (`-EBADMSG`).
- An irregular loop keeps receiving the previous frame, with a valid checksum.
- The period must be longer than 5 ms; 10 ms is the canonical value (AGENTS.md rule 8).
- A tare frame is one extra frame on the bus. The example sends it *instead of* that cycle's
  read, so the spacing stays 10 ms.

Use `osDelayUntil()`, not `osDelay()`, for the loop.

---

## Not confirmed on hardware

| What | Where it comes from |
|---|---|
| The whole sequence on a Moduline S1 | Never run. Compiled and linked only. |
| `BOOT_SETTLE_MS` 50, `POST_DETECT_MS` 300, `POST_CONFIG_MS` 100 | Copied from the 6-channel output module bring-up (`../output_module_6ch_s1/`), where they were measured. Not measured on a loadcell module. |
| That the module starts sending data frames within a few cycles at 10 ms | Read from `SharedModules/Src/ModuleCommunication.c` (preload logic). Not observed. |
| That configuration and tare now take effect | Shown on a PC against a transcription of the firmware's frame handling; the old driver fails that test, the corrected one passes. Not observed on a module. |
| That modules in the field run firmware `0fb0c53` | Unknown. A module with other firmware may expect other frames. |
| Scaling: the formula above, and that gain 128× suits a 2 mV/V cell | Read from the firmware source. No weight was put on a cell. |
| The behaviour with `LOADCELLSENSITIVITY_RAW` and `FullScale = 0` | Read from the firmware source. |
| Two modules on the two S1 slots | Not built or tried. The drivers have no bus lock: one shared mutex around every module call. |

When you do run this on hardware, the first things to look at in the RTT log are the line
`loadcell: config byte CH1 = 0x06 …`, then `refused=` (should stop growing within the first
second) and `age=` (should stay at 1).

---

## Related

- `../../AGENTS.md` rules 2, 4, 8, 13, 15, 16 and 17.
- `../output_module_6ch_s1/output_module_6ch_s1.md` — the S1 bring-up traps that apply to
  every module (SPI settings, stack size, one configuration upload).
- `../../code/modules/GO_module_loadcell.h` — the API, with the same facts per function.
