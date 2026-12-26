"""Package clean, matching Hampton Bay full and OTA images from one PIO build."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys

FLASH_SIZE = 0x400000
PARTITIONS = [
    (1, 2, 0x9000, 0x5000, b"nvs"),
    (1, 0, 0xE000, 0x2000, b"otadata"),
    (0, 0x10, 0x10000, 0x180000, b"app0"),
    (0, 0x11, 0x190000, 0x180000, b"app1"),
    (1, 0x82, 0x310000, 0xF0000, b"spiffs"),
]
FULL = "HamptonBay-WLED-FULL.bin"
OTA = "HamptonBay-WLED-OTA.bin"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def verify_partitions(data):
    """Reject incompatible offsets, sizes, flags or partition-table checksum."""
    require(0 < len(data) <= 0x1000, "Invalid partition table size")
    for index, expected in enumerate(PARTITIONS):
        magic, kind, subtype, offset, size, label, flags = struct.unpack_from(
            "<HBBII16sI", data, index * 32)
        require(magic == 0x50AA and flags == 0 and
                (kind, subtype, offset, size, label.rstrip(b"\0")) == expected,
                f"Unexpected partition {index}; review the new layout")
    end = len(PARTITIONS) * 32
    require(data[end:end+16] == b"\xeb\xeb" + b"\xff"*14 and
            data[end+16:end+32] == hashlib.md5(data[:end]).digest() and
            data[end+32:] == b"\xff" * (len(data)-end-32),
            "Partition-table MD5 or padding invalid")


def image_info(path):
    """Use esptool to validate both ESP images, including chip and flash header."""
    info = subprocess.check_output(
        [sys.executable, "-m", "esptool", "--chip", "esp32c6", "image-info", str(path)],
        text=True)
    for marker in ("Chip ID: 13 (ESP32-C6)", "Flash size: 4MB"):
        require(marker in info, f"{path.name}: missing {marker}")
    for prefix in ("Checksum:", "Validation hash:"):
        require(any(line.startswith(prefix) and line.endswith("(valid)")
                    for line in info.splitlines()), f"{path.name}: invalid {prefix}")
    return info


def package(build, selector, out):
    boot = build / "bootloader.bin"
    app = build / "firmware.bin"
    partition_data = (build / "partitions.bin").read_bytes()
    verify_partitions(partition_data)
    boot_info, app_info = image_info(boot), image_info(app)
    app_data = app.read_bytes()
    selector_data = selector.read_bytes()
    require(0 < len(app_data) <= 0x180000, "App exceeds OTA partition")
    require(b"HAMPTON_BAY_C6_HANDSHAKE_BENCH\0" in app_data[:1024],
            "Expected board release metadata missing")
    require("audioreactive_v1" in (build / "firmware.map").read_text(errors="replace"),
            "Native audio module missing from link map")
    # This is the framework's clean app0 selector, not a device flash dump.
    # Changes to its layout must be reviewed rather than silently installed.
    require(len(selector_data) == 0x2000 and sha(selector_data) ==
            "f94c5d786a7a8fab06ac5d10e33bf37711a6697636dc037559ea19cc410a17f0",
            "Unexpected framework boot_app0.bin")
    sections = [
        (0, boot.read_bytes(), 0x8000, "bootloader.bin"),
        (0x8000, partition_data, 0x9000, "partitions.bin"),
        (0xE000, selector_data, 0x10000, "boot_app0.bin"),
        (0x10000, app_data, 0x190000, "firmware.bin"),
    ]
    image = bytearray(b"\xff" * FLASH_SIZE)
    for offset, data, end, name in sections:
        require(0 < len(data) <= end-offset, f"{name} exceeds its flash region")
        image[offset:offset+len(data)] = data
    require(len(image) == FLASH_SIZE and image[0x10000:0x10000+len(app_data)] == app_data
            and image[0x9000:0xE000] == b"\xff"*0x5000
            and image[0x190000:] == b"\xff"*(FLASH_SIZE-0x190000),
            "Full image does not contain clean NVS, app1 and filesystem")
    out.mkdir(parents=True, exist_ok=False)
    images = {FULL: bytes(image), OTA: app_data}
    for name, data in images.items():
        (out / name).write_bytes(data)
    manifest = {
        "model": "SQHDK03-15PSL / WWL02_V1.1",
        "chip": "ESP32-C6FH4",
        "flash_bytes": FLASH_SIZE,
        "build_env": os.environ["BUILD_ENV"],
        "board_commit": os.environ["BOARD_SHA"],
        "upstream_tag": os.environ["UPSTREAM_TAG"],
        "upstream_commit": os.environ["UPSTREAM_SHA"],
        "build_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        "status": "CI build candidate; physical validation required",
        "layout": {hex(offset): name for offset, _, _, name in sections},
        # Keep top-level OTA metadata for previous manifest consumers.
        "sha256": sha(app_data), "bytes": len(app_data),
        "images": {name: {"sha256": sha(data), "bytes": len(data)}
                   for name, data in images.items()},
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")
    (out / "SHA256SUMS.txt").write_text("".join(
        f"{sha(data)}  {name}\n" for name, data in images.items()), encoding="utf-8")
    (out / "image-info.txt").write_text(boot_info+"\n"+app_info, encoding="utf-8")
    # Keep the installer's expected hash independent of its adjacent manifest.
    template = Path(__file__).with_name("flash_hamptonbay.py").read_text(encoding="utf-8")
    require(template.count("__INITIAL_SHA256__") == 1, "Installer digest marker missing")
    (out / "flash_hamptonbay.py").write_text(
        template.replace("__INITIAL_SHA256__", sha(image)), encoding="utf-8")
    (out / "README.md").write_text(Path(__file__).with_name("INSTALL.md").read_text(encoding="utf-8"),
                                   encoding="utf-8")
    subprocess.run([sys.executable, str(out / "flash_hamptonbay.py"), "--check-kit"], check=True)
    print(f"Packaged {FULL} ({len(image)} bytes) and {OTA} ({len(app_data)} bytes)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--selector", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    package(args.build, args.selector, args.out)
