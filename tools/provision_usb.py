#!/usr/bin/env python3
"""Provision a tracker's MQTT credentials over the USB console.

    ~/.platformio/penv/bin/python tools/provision_usb.py [--port /dev/cu.usbmodemXXXX]
        [--host mqtt.tracker.shuvoo.com] [--port-mqtt 1883] [--no-reboot]

Reads the IMEI from the tracker (`status`), sets mqtt_user = IMEI and asks for the
password without echo (getpass) - it is sent only to the device, never printed. The
console echoes commands, so everything read back is masked. Then reboots the tracker.

Board quirk (ESP32-S3 USB-Serial/JTAG): the port is opened with DTR/RTS asserted so
opening it does NOT reset the chip into ROM download mode.
"""

from __future__ import annotations

import argparse
import getpass
import glob
import re
import sys
import time

import serial


def open_port(path: str | None) -> serial.Serial:
    ports = [path] if path else sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("no tracker found on USB")
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = ports[0], 115200, 0.2
    s.dtr = True
    s.rts = True
    s.open()
    return s


def cmd(s: serial.Serial, line: str, wait: float = 2.0) -> str:
    s.reset_input_buffer()
    s.write((line + "\r\n").encode())
    end, buf = time.time() + wait, b""
    while time.time() < end:
        buf += s.read(4096)
    return buf.decode(errors="replace")


def masked(text: str) -> str:
    return re.sub(r"(mqtt_pass\S*\s+)\S+", r"\1<masked>", text)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port")
    ap.add_argument("--host", default="mqtt.tracker.shuvoo.com")
    ap.add_argument("--port-mqtt", type=int, default=1883)
    ap.add_argument("--no-reboot", action="store_true")
    a = ap.parse_args()

    s = open_port(a.port)
    # the console shares the USB line with log output and the tracker may be (re)starting:
    # one garbled answer must not end the run - retry for ~30 s before giving up
    m = None
    for _ in range(10):
        m = re.search(r"device id (\d{15})", cmd(s, "status", 3))
        if m:
            break
        time.sleep(0.5)
    if not m:
        sys.exit("could not read the IMEI after 10 tries - is the tracker running (not in download mode)?")
    imei = m.group(1)
    print(f"tracker IMEI {imei} on {s.port}")
    pw = getpass.getpass(f"MQTT password for {imei} (as configured on the broker): ")
    if len(pw) < 8:
        sys.exit("password too short - nothing changed")
    for line in (
        f"config set mqtt_host {a.host}",
        f"config set mqtt_port {a.port_mqtt}",
        f"config set mqtt_user {imei}",
        f"config set mqtt_pass {pw}",
    ):
        raw = cmd(s, line)
        # check the raw answer: masking hides the word after "mqtt_pass", which is "saved"
        ok = re.search(r"\b" + line.split()[2] + r"\s+saved\b", raw) is not None
        out = masked(raw)
        print(("ok    " if ok else "FAIL  ") + masked(line))
        if not ok:
            sys.exit("provisioning failed:\n" + out[-400:])
    if not a.no_reboot:
        cmd(s, "reboot", 1)
        print("rebooting - the tracker connects to the broker within ~1 minute")
    s.close()


if __name__ == "__main__":
    main()
