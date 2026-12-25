# Hampton Bay SQHDK03-15PSL (WWL02_V1.1)

This is the original 36 V Hubspace permanent outdoor light controller, with an
ESP32-C6FH4 (4 MiB flash) and a separate Afero coprocessor. No permanent
hardware changes are required for the currently verified 10/20-puck bench
setup. The extended-length build supports arbitrary counts from 1 through 60 in software. It is
still a development target; the extended lengths and long-run operation
have not been physically validated.

## Build

From the WLED checkout, build the tracked target (no local override required):

    pio run -e hamptonbay_sqhdk03_15psl

The target uses the standard ESP32-C6 4 MiB OTA partition layout. It retains the
legacy experimental release metadata for OTA compatibility with the already
installed bench images; the target itself is now explicitly named for the
board. Do not upload a generic ESP32-C6 firmware to this hardware.

## Hardware

| Function | Signal |
| --- | --- |
| LED data | GPIO12, inverted custom 48-bit protocol |
| Native 36 V LED rail | GPIO0, high-side load switch |
| Current sensor | ADC1 channel 5 / GPIO5, 12-bit 12 dB |
| Afero host UART | GPIO4 RX, GPIO20 TX, 115200 8N1 |
| Onboard microphone | ADC1 channel 3 / GPIO3; experimental, not enabled |
| Supply | Original 36 V, 1 A adapter |
| String count | 10 pucks per segment, up to 60 per manual |

The custom bus channel layout is CW, WW, unused, R, B, G with 333/1000 and
667/667 ns timings, inverted data and 65 us reset. The original firmware's
length probe uses SPI and is separate from ordinary RMT rendering.

## Code organization

- board_types.h: fixed pin assignments, geometry and boot policy.
- board.h: minimal public interface used by the WLED core.
- controller.cpp: Afero handshake and length detection, native rail control,
  independent current-sense guard, startup probe timer and ADC liveness watchdog.
- protocol.h and length_model.h: protocol parser and length inference.
- render.cpp: custom bus configuration and complete frame rendering.
- cct_reference.h, color_mix.h, factory_budget.h, frame_load.h: calibrated
  CCT, balanced RGBW, factory-derived length budget and frame load estimation.
- output_policy.h: measured 10/20-puck threshold policy and filtering.

Core integration is guarded by WLED_BOARD_HAMPTON_BAY; other builds do not
activate the board or allocate its frame cache. The generic empty-strip
framebuffer correction is independent of this controller.

## Current validation scope

- Tested supervised 10- and 20-puck operation on the prior frame-load build.
- Detects count before configuring the bus; fails closed on zero/invalid count.
- Arbitrary physical counts from 1–60 are admitted; zero, invalid count,
  and incompatible powered-dark baseline leave the rail off.
- The fixed 180-second session timer is removed. A 250ms ADC liveness guard
  checked every 100ms latches the rail off if monitoring stops. The separate
  ten-second startup probe timer remains.
- The 10/20-puck 450/756 mV sustained, 450/789 mV instantaneous limits and
  frame budgets are unchanged. Intermediate lengths are interpolated;
  below ten, load deltas scale by count. Estimates above 20 extrapolate only
  idle baseline (~38 mV per ten pucks with widened tolerance); absolute
  cutoffs do not exceed the tested 20-puck thresholds. The whole-frame
  model subtracts worst-case predicted idle from the measured 729 mV
  stock 20-puck neutral-white total. Probe cutoff is now 410 mV, permitting
  predicted 60-puck idle and a single red probe response.
- Current-sense mV are relative measurements, not amps. These larger-length
  estimates are provisional, not a measured stock envelope or thermal rating.
- Audio work is intentionally isolated in a separate experimental branch,
  since the analog microphone shares ADC1 with current sensing and the first
  audio test impaired responsiveness.
- Cold power cycling is required after OTA to restart the Afero coprocessor.
- Only upload OTA firmware built with the Hampton Bay target. Stock WLED
  replaces the application and lacks the board's startup, rail, protocol and
  load handling. Standard WLED OTA release-name validation distinguishes our
  retained HAMPTON_BAY_C6_HANDSHAKE_BENCH metadata; do not bypass it.
- Ordinary OFF/ON no longer has a cumulative runtime limit; actual sensor faults still latch output off.
- Before release: validate all supported physical lengths and worst-case
  effects with a calibrated DC current/voltage meter, sustained-load thermal
  tests, fault handling and boot/OTA/recovery. Do not remove protection simply
  because an animation works.

## Recovery

Make two independently read, byte-identical flash backups before replacing
factory firmware. Use the original device identity and verified image hashes.
Serial app-only recovery must check the OTA selector and active partition.
The WLED layout has app0 at 0x10000 and app1 at 0x190000, each 0x180000 bytes;
otadata is at 0xe000. Never assume app0 remains active after wireless updates,
and preserve NVS and the bootloader. The standard WLED OTA route is preferable
when responsive. No protected factory binary or private configuration is part
of this source contribution.

## Fork maintenance and updates

The Hampton Bay source branch on the personal WLED fork is `hamptonbay`.
The `Hampton Bay firmware candidates` Actions workflow builds the current
branch on push or manual dispatch; its daily check fetches the most recent
stable release from the official wled/WLED repository. If the release is
newer than the board source, it attempts a merge in the disposable CI
checkout and builds the dedicated environment. An incompatible merge,
failed compile, or failed firmware validation produces no artifact. The
workflow never pushes merges upstream or installs firmware.

Candidate artifacts contain the OTA app and SHA-256 manifest. They are not
automatically published as tested releases. Download a candidate from
Actions, test it on a bench controller, and use WLED's normal OTA interface
to install the verified Hampton Bay app. Generic WLED release binaries do
not contain the necessary board logic. No credentials, factory dumps, or
per-device flash backups are needed for CI.
