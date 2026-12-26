# Hampton Bay WLED firmware candidate

For SQHDK03-15PSL / WWL02_V1.1 with ESP32-C6FH4, 4 MiB flash only.

- **HamptonBay-WLED-FULL.bin**: clean first-time serial installation at 0x0.
  Contains the bootloader, partition table, app0 selector and the latest WLED
  app. NVS, app1 and filesystem are blank; no factory dumps or device settings.
- **HamptonBay-WLED-OTA.bin**: matching app-only image for the WLED web updater.
  Never flash this file at 0x0. Never use FULL in the web updater.
- **flash_hamptonbay.py**: backup, verified installation and same-device restore.
- **manifest.json / SHA256SUMS.txt**: sizes, source, layout and both image hashes.

These are CI candidates; physical validation of each new binary is still needed.

## First conversion from stock Hubspace

1. Verify the exact board and unplug the supply and pucks before wiring.
   On the C6 (not Afero), connect UART TX to adapter RX, RX to adapter TX,
   GND to GND using 3.3 V logic. GPIO9 to GND; GPIO8 remains high by default.
   MODE_N through 1 kΩ to GND temporarily. Use the proven supply arrangement;
   never back-feed power. Cold boot into ROM download mode.
2. In the extracted folder install esptool 5.7.0 and check the kit:
   ```
   python -m pip install esptool==5.7.0
   python flash_hamptonbay.py --check-kit
   python flash_hamptonbay.py --port COM4 --install
   ```
   Substitute the actual COM port. The installer reads the original 4 MiB twice,
   checks chip, MAC, security and factory layout, requires matching backups and
   explicit confirmation, writes the full image and verifies it byte-for-byte.
3. Keep both original backups private, one set per controller. Power off, remove
   the temporary UART and boot straps, reconnect the pucks with power off and
   cold boot. Join WLED-AP and configure Wi-Fi. Verify the reported puck count,
   effects, and stable operation. Afero fallback can take up to 15 seconds.

## Later updates

Use **HamptonBay-WLED-OTA.bin** in WLED's firmware update page; settings stay
intact. Do not install generic WLED images, or bypass OTA compatibility checks.
After an update, verify detection, lighting and audio. A clean FULL install wipes
C6 settings; reserve it for stock conversion or deliberate recovery.

## Restore stock

Use the original controller's backup folder:
```
python flash_hamptonbay.py --port COM4 --restore "path/to/MAC-TIMESTAMP"
```
The installer checks the device MAC and both backup hashes before restoring.
