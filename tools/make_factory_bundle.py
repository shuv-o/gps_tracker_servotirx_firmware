#!/usr/bin/env python3
"""Build the factory firmware bundle for the factory station (web portal docs/FACTORY.md).

    ~/.platformio/penv/bin/pio run -e fleet_tracker
    python3 tools/make_factory_bundle.py [--out dist/] [--env fleet_tracker]

Writes ``dist/servotrix-fw-<version>-<hw>.zip`` holding the four flash images exactly as
``pio run -t upload`` writes them (bootloader 0x0, partitions 0x8000, boot_app0 0xe000,
app 0x10000) and ``manifest.json``: version, hardware revision, esptool flash settings and
the SHA-256 of every image. The station refuses a bundle whose images do not match the
manifest or whose version is not the one inside the app image. If the app was signed for
OTA (``tools/fw_sign.py sign``), the signature manifest is included too.

Only the bundle goes to the factory - never the source tree or a signing key.
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import json
import os
import re
import sys
import time
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FLASH = {"mode": "dio", "freq": "80m", "size": "16MB"}  # as PlatformIO's upload (platformio.ini)


def version_h() -> tuple[str, str]:
    text = open(os.path.join(ROOT, "include", "fw_version.h")).read()
    fw = re.search(r'#define FW_VERSION\s+"([^"]+)"', text)
    hw = re.search(r'#define HW_REVISION\s+"([^"]+)"', text)
    if not fw or not hw:
        sys.exit("FW_VERSION / HW_REVISION not found in include/fw_version.h")
    return fw.group(1), hw.group(1)


def boot_app0() -> str:
    hits = sorted(
        glob.glob(
            os.path.expanduser(
                "~/.platformio/packages/framework-arduinoespressif32*/tools/partitions/boot_app0.bin"
            )
        )
    )
    if not hits:
        sys.exit("boot_app0.bin not found (PlatformIO framework-arduinoespressif32 missing)")
    return hits[-1]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--env", default="fleet_tracker")
    ap.add_argument("--out", default=os.path.join(ROOT, "dist"))
    a = ap.parse_args()

    fw, hw = version_h()
    build = os.path.join(ROOT, ".pio", "build", a.env)
    images = [
        (0x0000, os.path.join(build, "bootloader.bin"), "bootloader.bin"),
        (0x8000, os.path.join(build, "partitions.bin"), "partitions.bin"),
        (0xE000, boot_app0(), "boot_app0.bin"),
        (0x10000, os.path.join(build, "firmware.bin"), "firmware.bin"),
    ]
    for _, path, _ in images:
        if not os.path.isfile(path):
            sys.exit(f"missing {path} - run: pio run -e {a.env}")
    app = open(images[3][1], "rb").read()
    if fw.encode() not in app or hw.encode() not in app:
        sys.exit("firmware.bin does not contain FW_VERSION / HW_REVISION - rebuild it")

    manifest = {
        "format": 1,
        "product": "servotrix-tracker",
        "fw": fw,
        "hw": hw,
        "chip": "esp32s3",
        "built": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "flash": FLASH,
        "images": [],
    }
    os.makedirs(a.out, exist_ok=True)
    out = os.path.join(a.out, f"servotrix-fw-{fw}-{hw}.zip")
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for offset, path, name in images:
            data = open(path, "rb").read()
            manifest["images"].append(
                {
                    "offset": offset,
                    "file": name,
                    "size": len(data),
                    "sha256": hashlib.sha256(data).hexdigest(),
                }
            )
            z.writestr(name, data)
        sig = images[3][1] + ".sig.json"
        if os.path.isfile(sig):
            z.write(sig, "firmware.bin.sig.json")
            manifest["ota_signature"] = "firmware.bin.sig.json"
        z.writestr("manifest.json", json.dumps(manifest, indent=2))
    print(f"{out}  ({fw}, {hw})")


if __name__ == "__main__":
    main()
