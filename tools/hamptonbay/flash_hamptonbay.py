"""Stock-controller installer for Hampton Bay SQHDK03-15PSL, WWL02_V1.1.

No serial operations occur for --check-kit or --help. Install requires two
matching full reads and an explicit confirmation; restore is MAC-bound.
"""
import argparse
import datetime
import hashlib
import importlib.metadata
import json
import pathlib
import struct
import sys

HERE = pathlib.Path(__file__).resolve().parent
SIZE = 0x400000
MODEL = "SQHDK03-15PSL / WWL02_V1.1"
INITIAL = "HamptonBay-WLED-FULL.bin"
# Keep the expected initial-image digest independent of the adjacent manifest.
INITIAL_HASH = "__INITIAL_SHA256__"

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def digest(data):
    return hashlib.sha256(data).hexdigest()

def check_kit():
    manifest = json.loads((HERE / "manifest.json").read_text())
    require(manifest["model"] == MODEL, "Wrong kit model")
    require(set(manifest["images"]) == {INITIAL, "HamptonBay-WLED-OTA.bin"}, "Missing or unexpected images")
    for name, info in manifest["images"].items():
        require(pathlib.Path(name).name == name, "Invalid image path")
        data = (HERE / name).read_bytes()
        require(len(data) == info["bytes"] and digest(data) == info["sha256"],
                f"Corrupt image: {name}")
    data = (HERE / INITIAL).read_bytes()
    require(len(data) == SIZE and digest(data) == INITIAL_HASH, "Wrong full image")
    require(data[0x9000:0xe000] == b"\xff" * 0x5000, "NVS is not blank")
    require(data[0x10000] == 0xe9 and data[0x190000:] == b"\xff" * (SIZE-0x190000),
            "Invalid app/empty partition layout")
    app = (HERE / "HamptonBay-WLED-OTA.bin").read_bytes()
    require(0 < len(app) <= 0x180000 and data[0x10000:0x10000+len(app)] == app,
            "Full and OTA apps differ")
    return data

def factory_layout(data):
    # Refuse to treat an already-converted or unrelated board as factory stock.
    if len(data) != SIZE or data[0] != 0xe9 or data[0x10000] != 0xe9:
        return False
    for offset in range(0x8000, 0x9000, 32):
        magic, kind, subtype, address, size, label, flags = struct.unpack_from(
            "<HBBII16sI", data, offset)
        if magic != 0x50aa:
            break
        if (kind, subtype, address, size, label.rstrip(b"\0")) == (
                0, 0, 0x10000, 0x100000, b"factory"):
            return True
    return False

def write_new(path, data):
    with path.open("xb") as f:
        f.write(data)
        f.flush()
        import os
        os.fsync(f.fileno())

def save_backup(backup_root, mac, first, second):
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder = backup_root / f"{mac}-{stamp}"
    folder.mkdir(parents=True, exist_ok=False)
    write_new(folder / "factory-read1.bin", first)
    write_new(folder / "factory-read2.bin", second)
    require(first == second and len(first) == SIZE, f"Backup mismatch. No write; see {folder}")
    require(factory_layout(first), f"Unexpected factory layout. No write; see {folder}")
    rec = {"model": MODEL, "mac": mac, "bytes": SIZE, "sha256": digest(first),
           "created_utc": stamp}
    write_new(folder / "backup.json", (json.dumps(rec, indent=2) + "\n").encode())
    require((folder / "factory-read1.bin").read_bytes() == first
            and (folder / "factory-read2.bin").read_bytes() == second,
            "Backup read-back failed")
    return folder

def load_backup(folder, mac):
    rec = json.loads((folder / "backup.json").read_text())
    require(rec["model"] == MODEL and rec["mac"] == mac and rec["bytes"] == SIZE,
            "Backup belongs to another controller or is invalid")
    a, b = [(folder / name).read_bytes() for name in ("factory-read1.bin", "factory-read2.bin")]
    require(a == b and factory_layout(a) and digest(a) == rec["sha256"],
            "Factory backup failed verification")
    return a

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM4", help="Waveshare UART port")
    parser.add_argument("--baud", type=int, default=460800, choices=(115200, 460800))
    parser.add_argument("--backup-root", type=pathlib.Path, default=HERE.parent / "private-controller-backups")
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--check-kit", action="store_true")
    action.add_argument("--install", action="store_true")
    action.add_argument("--restore", type=pathlib.Path, metavar="BACKUP_FOLDER")
    args = parser.parse_args()
    image = check_kit()
    print("Kit image hashes and layout verified.", flush=True)
    if args.check_kit:
        return
    require(importlib.metadata.version("esptool") == "5.7.0",
            "This installer was written for esptool 5.7.0.")
    from esptool import cmds
    print("Confirm PCB WWL02_V1.1 / SQHDK03-15PSL, pucks disconnected, wiring done power-off,")
    print("C6 UART connected at 3.3 V logic, and the C6 in ROM download mode.")
    print("Use only the previously verified programming power arrangement; never back-feed the 3.3 V rail.")
    require(input("Type SQHDK03-15PSL to continue: ").strip() == "SQHDK03-15PSL",
            "Cancelled before connecting")
    esp = None
    try:
        esp = cmds.detect_chip(port=args.port, baud=115200, connect_mode="no-reset")
        require(esp.CHIP_NAME == "ESP32-C6" and "ESP32-C6FH4" in esp.get_chip_description(),
                "Not the expected ESP32-C6FH4")
        require(not esp.IS_STUB, "Cold-reset into ROM download mode and retry")
        require(not esp.secure_download_mode and not esp.get_secure_boot_enabled()
                and not esp.get_flash_encryption_enabled(),
                "Secure boot/encryption/download protection present; no write")
        mac = bytes(esp.read_mac()).hex()
        print(f"C6 hardware MAC: {mac}")
        esp = esp.run_stub()
        cmds.attach_flash(esp)
        require(cmds.detect_flash_size(esp) == "4MB", "Unexpected flash size")
        if args.baud != 115200:
            esp.change_baud(args.baud)
        if args.restore:
            image = load_backup(args.restore.resolve(), mac)
            confirm = "RESTORE " + mac
        else:
            print("Reading full C6 flash twice before replacing stock firmware.", flush=True)
            first = cmds.read_flash(esp, 0, SIZE, flash_size="4MB")
            second = cmds.read_flash(esp, 0, SIZE, flash_size="4MB")
            folder = save_backup(args.backup_root.resolve(), mac, first, second)
            print(f"Two matching, verified private backups saved in {folder}")
            confirm = "FLASH " + mac
        print("The next step will overwrite all 4 MiB of C6 flash, including settings.")
        require(input(f"Type {confirm} to proceed: ").strip() == confirm, "Cancelled; no write")
        require(bytes(esp.read_mac()).hex() == mac, "Device changed; no write")
        # Keep the exact image bytes, never force past esptool security checks.
        cmds.write_flash(esp, [(0, image)], flash_freq="keep", flash_mode="keep",
                         flash_size="keep", force=False)
        print("Reading whole flash back to verify exact bytes.", flush=True)
        require(cmds.read_flash(esp, 0, SIZE, flash_size="4MB") == image,
                "Readback mismatch. Keep in download mode and investigate.")
        print("SUCCESS: full flash readback matches SHA-256 " + digest(image), flush=True)
        print("Disconnect all temporary straps and UART power, then cold boot.")
    finally:
        if esp is not None:
            esp._port.close()

if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as error:
        print(f"STOPPED: {error}", file=sys.stderr)
        sys.exit(1)
