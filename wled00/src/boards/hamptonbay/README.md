# Hampton Bay SQHDK03-15PSL (WWL02_V1.1)

This is the original 36 V Hubspace permanent outdoor light controller, with an
ESP32-C6FH4 (4 MiB flash) and a separate Afero coprocessor. WLED has been
demonstrated on original hardware without permanent modifications, including
20 pucks on a bench string and 50 installed outdoor pucks through a stock
extension. Supported detected lengths are 1 through 60; other physical lengths,
long-term reliability, current and thermal qualification remain to validate.

## Build

Build the native-audio target used on both tested controllers:

    pio run -e hamptonbay_sqhdk03_15psl_audio_bench

It extends the dedicated board target and enables WLED's existing analog audio
usermod on GPIO3. The GitHub Actions workflow builds this exact environment.
The target uses the standard ESP32-C6 4 MiB OTA partition layout and retains the
legacy experimental release name for compatibility with installed images.
Never install a generic ESP32-C6 WLED binary on this hardware.

## Hardware

| Function | Signal |
| --- | --- |
| LED data | GPIO12, inverted custom 48-bit protocol |
| Native 36 V LED rail | GPIO0, high-side load switch |
| Current sensor | ADC1 channel 5 / GPIO5, 12-bit 12 dB |
| Afero host UART | GPIO4 RX, GPIO20 TX, 115200 8N1 |
| Onboard microphone | ADC1 channel 3 / GPIO3, native WLED analog audio |
| Supply | Original 36 V, 1 A adapter |
| String count | 10 pucks per segment, up to 60 per manual |

The custom bus channel layout is CW, WW, unused, R, B, G with 333/1000 and
667/667 ns timings, inverted data and a 65 us reset. The factory-style
length probe uses SPI, separate from normal RMT rendering.

## Code organization

- board_types.h and board.h: pins, geometry and minimal WLED interface.
- controller.cpp: physical length detection, startup-only ADC lifecycle,
  native rail control, Afero handshake and diagnostics.
- protocol.h, peer_policy.h, length_model.h: UART protocol, bounded local
  readiness fallback, and relative ADC detection.
- render.cpp: custom bus configuration and full-frame rendering.
- cct_reference.h, color_mix.h, factory_budget.h, frame_load.h: CCT, balanced
  RGBW, factory-derived per-pixel budget and feed-forward frame-load modeling.
- output_policy.h: supporting output-policy and model helpers.
- button_trace.h: passive hardware-button diagnostics; button actions are
  not implemented yet.

Integration is guarded by WLED_BOARD_HAMPTON_BAY; ordinary builds do not
activate the board or allocate its frame cache.

## Current validation scope

- Original power rail, addressable RGB and warm/cool white control confirmed.
- Power on, send black, wait 500 ms, measure the dark baseline, and detect
  relative ADC changes from indexed test pulses. An invalid, ambiguous or zero
  result leaves normal output disabled. The ten-second probe timer remains.
- The ADC is released after detection, permitting the native analog audio
  module; normal lighting uses a factory-derived calculated per-puck and
  feed-forward whole-frame budget, not a continuous measured-mV cutoff.
  These are model-based estimates, not a calibrated electrical current limit.
- Local output is permitted after valid length and ADC handoff plus either the
  Afero length acknowledgment or a 15-second startup timeout. This covers both
  silent and partially responsive peers. Later Afero packets do not revoke
  WLED ownership. The native rail remains off when WLED is off.
- The latest 50-puck outdoor test included a cold power-cycle after OTA:
  Afero sent three maps with 60 records and no length ACK, WLED detected the
  actual 50 and entered incomplete-handshake fallback. The user confirmed the
  lights worked. The second board also accepted the same OTA and detected 20.
- Sound processing runs on both; sound-reactive behavior confirmed on bench,
  outdoor mic sensitivity and gain still need characterization.
- Longer-duration operation, 60-puck and arbitrary physical lengths, maximum
  mixed-white/RGB loads, thermal behavior, and repeated cold-start and recovery
  remain to be qualified. Use the stock 36 V supply. Do not bypass the power
  switch or override generic firmware OTA validation.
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

Candidate artifacts contain the full 4 MiB stock-controller installation image,
the matching OTA app, backup/install/restore script, instructions and SHA-256 manifest.
Use FULL only for initial serial conversion at 0x0; use OTA for wireless updates.
Both images are generated from the same build and checked before upload. They are not
automatically published as tested releases. Download a candidate from
Actions, test it on a bench controller, and use WLED's normal OTA interface
to install the verified Hampton Bay app. Generic WLED release binaries do
not contain the necessary board logic. No credentials, factory dumps, or
per-device flash backups are needed for CI.
