#!/usr/bin/env python3
"""Soak monitor: record a USB-connected tracker for days and flag every restart.

Why: "stable" has to be shown on hardware - the tracker runs 24/7 on its real supply
and every reset, USB loss, heap or stack trend is recorded with the tracker's own
explanation (boot reason, crash summary, "last moments" record, firmware >= 1.1.24).

What it does (runs until stopped; survives the tracker restarting and USB coming and
going):
  * keeps the console open (DTR/RTS asserted BEFORE open: clearing them resets the
    ESP32-S3 into download mode) and appends every line, host-timestamped, to
    <dir>/console-YYYY-MM-DD.log
  * every --every seconds sends `status` and `tasks`, parses them into one row of
    <dir>/samples.csv (uptime, boot, reset reason, network, MQTT, power, heap, stacks,
    queue, modem / CAN wait counters)
  * writes <dir>/events.log: monitor start/stop, USB gone/back, every new boot with its
    reason, crash, stall and "before this reset" record, errors (" E [") and watchdog
    reports
  * <dir>/cmd.txt: lines written there are sent to the console once (then the file is
    removed) - so others can query the tracker while this holds the port; answers are in
    the console log
  * <dir>/monitor.pid while running; SIGTERM / Ctrl-C stops it cleanly

Report: tools/soak_report.py <dir>.

Usage:
  uv run --with pyserial python tools/soak_monitor.py --port /dev/cu.usbmodem11301 \
      --dir soak-logs/2026-12-17 [--every 600]
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import os
import re
import signal
import sys
import time

import serial

STATUS_RE = {
    "fw": re.compile(r"^fleet-tracker (\S+)(?: \((\w+)\))?\s+hw \S+\s+up (\d+)s\s+boot #(\d+) \(([^)]*)\)"),
    "net": re.compile(r"^NET phase=(\S+)(?: rat=(\S+))?"),
    "csq": re.compile(r"^\s+CSQ (\d+)\s+RSRP (-?\d+)"),
    "mqtt": re.compile(r"^MQTT (\S+).*?fails=(\d+)"),
    "power": re.compile(r"^power: (\S+?),? cpu (\d+) MHz"),
    "queue": re.compile(r"^queue: RAM (\d+)\s+flash (\d+) records"),
    "uart": re.compile(r"^\s+UART RX wait: events (in use|NOT WORKING).*?polled (\d+)"),
    "can": re.compile(r"^\s+RX wait: nINT (in use|NOT WORKING).*?polled (\d+)"),
    "msleep": re.compile(r"^\s+modem sleep .*?releases (\d+)\s+wakes (\d+)\s+wake failures (\d+)"),
    "crash": re.compile(r"^last crash: (.*)$"),
    "heap": re.compile(r"^internal free (\d+) min (\d+) largest (\d+) \| psram free (\d+) min (\d+)"),
    "task": re.compile(r"^(main|local|cell|obd|app|console)\s+(\d+)\s+(\d+)ms"),
}
FIELDS = [
    "host_time", "fw", "build", "up_s", "boot", "reset", "net", "rat", "csq", "rsrp", "mqtt",
    "mqtt_fails", "power", "cpu_mhz", "q_ram", "q_flash", "uart_wait", "uart_polled",
    "can_wait", "can_polled", "msleep_rel", "msleep_wakes", "msleep_fail", "heap_free",
    "heap_min", "heap_largest", "psram_free", "psram_min", "stack_min", "stack_min_task",
    "crash",
]
EVENT_RE = re.compile(
    r"\[SUP\] (boot #|last crash|rebooted because|previous reboot|before this reset|power-on reset)"
    r"| E \[|\[EVT\] watchdog|\[EVT\] error|task '.*' stalled|Guru Meditation|abort\(\)|Backtrace"
)


def now() -> str:
    return dt.datetime.now().astimezone().isoformat(timespec="seconds")


class Monitor:
    def __init__(self, port: str, out_dir: str, every: int):
        self.port, self.dir, self.every = port, out_dir, every
        os.makedirs(out_dir, exist_ok=True)
        self.ser: serial.Serial | None = None
        self.buf = b""
        self.capture: list[str] | None = None  # lines of a status/tasks answer being parsed
        self.last_boot: int | None = None
        self.last_up: int | None = None
        self.running = True
        self.csv_path = os.path.join(out_dir, "samples.csv")
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, "w", newline="") as f:
                csv.writer(f).writerow(FIELDS)

    # ---------------------------------------------------------------- files
    def console(self, line: str) -> None:
        path = os.path.join(self.dir, f"console-{dt.date.today().isoformat()}.log")
        with open(path, "a", encoding="utf-8", errors="replace") as f:
            f.write(f"{now()} {line}\n")

    def event(self, text: str) -> None:
        with open(os.path.join(self.dir, "events.log"), "a", encoding="utf-8") as f:
            f.write(f"{now()} {text}\n")

    # ---------------------------------------------------------------- serial
    def open(self) -> bool:
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = self.port, 115200, 0.2
            s.dtr = s.rts = True  # before open(): never pulse the ESP32-S3 into download mode
            s.open()
            self.ser = s
            return True
        except (serial.SerialException, OSError):
            self.ser = None
            return False

    def send(self, cmd: str) -> bool:
        if not self.ser:
            return False
        try:
            self.ser.write(("\r" + cmd + "\r").encode())  # leading CR clears a partial line
            return True
        except (serial.SerialException, OSError):
            self.lost()
            return False

    def lost(self) -> None:
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.event("USB GONE (tracker reset, power loss or cable)")

    # ---------------------------------------------------------------- parsing
    def on_line(self, line: str) -> None:
        self.console(line)
        if EVENT_RE.search(line):
            self.event("tracker: " + line.strip())
        if self.capture is not None:
            self.capture.append(line)

    def sample(self) -> None:
        """status + tasks -> one CSV row (and a reboot check from the uptime)."""
        self.capture = []
        if not (self.send("status") and self.wait(2.5) and self.send("tasks") and self.wait(1.5)):
            self.capture = None
            return
        lines, self.capture = self.capture, None
        row: dict[str, object] = {"host_time": now()}
        stacks: list[tuple[int, str]] = []
        for ln in lines:
            for key, rx in STATUS_RE.items():
                m = rx.search(ln)
                if not m:
                    continue
                g = m.groups()
                if key == "fw":
                    row.update(fw=g[0], build=g[1] or "", up_s=int(g[2]), boot=int(g[3]), reset=g[4])
                elif key == "net":
                    row.update(net=g[0], rat=g[1] or "")
                elif key == "csq":
                    row.update(csq=int(g[0]), rsrp=int(g[1]))
                elif key == "mqtt":
                    row.update(mqtt=g[0], mqtt_fails=int(g[1]))
                elif key == "power":
                    row.update(power=g[0], cpu_mhz=int(g[1]))
                elif key == "queue":
                    row.update(q_ram=int(g[0]), q_flash=int(g[1]))
                elif key == "uart":
                    row.update(uart_wait=g[0], uart_polled=int(g[1]))
                elif key == "can":
                    row.update(can_wait=g[0], can_polled=int(g[1]))
                elif key == "msleep":
                    row.update(msleep_rel=int(g[0]), msleep_wakes=int(g[1]), msleep_fail=int(g[2]))
                elif key == "crash":
                    row.update(crash=g[0][:120])
                elif key == "heap":
                    row.update(
                        heap_free=int(g[0]), heap_min=int(g[1]), heap_largest=int(g[2]),
                        psram_free=int(g[3]), psram_min=int(g[4]),
                    )
                elif key == "task":
                    stacks.append((int(g[1]), g[0]))
        if stacks:
            v, t = min(stacks)
            row.update(stack_min=v, stack_min_task=t)
        if "boot" not in row:
            return  # garbled answer: try again next period
        boot, up = int(row["boot"]), int(row["up_s"])
        if self.last_boot is not None and (boot != self.last_boot or (self.last_up is not None and up < self.last_up)):
            self.event(f"RESTART detected: boot #{self.last_boot} -> #{boot}, reset reason '{row['reset']}', "
                       f"up {up} s" + (f", last crash: {row.get('crash')}" if row.get("crash") else ""))
            self.send("logs 8000")  # the boot log ("before this reset", crash, stall) -> console log
            self.wait(2.0)
        elif self.last_boot is None:
            self.event(f"first sample: fw {row.get('fw')} ({row.get('build')}), boot #{boot}, up {up} s, "
                       f"reset '{row['reset']}'")
        self.last_boot, self.last_up = boot, up
        with open(self.csv_path, "a", newline="") as f:
            csv.writer(f).writerow([row.get(k, "") for k in FIELDS])

    def wait(self, secs: float) -> bool:
        """Read for `secs`; False if the port went away."""
        end = time.monotonic() + secs
        while time.monotonic() < end:
            if not self.pump():
                return False
        return True

    def pump(self) -> bool:
        if not self.ser:
            return False
        try:
            data = self.ser.read(4096)
        except (serial.SerialException, OSError):
            self.lost()
            return False
        if data:
            self.buf += data
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                self.on_line(raw.decode("utf-8", "replace").rstrip("\r"))
            if len(self.buf) > 8192:  # no newline for long: flush it anyway
                self.on_line(self.buf.decode("utf-8", "replace"))
                self.buf = b""
        return True

    def commands(self) -> None:
        path = os.path.join(self.dir, "cmd.txt")
        if not os.path.exists(path):
            return
        try:
            with open(path) as f:
                cmds = [c.strip() for c in f if c.strip()]
            os.remove(path)
        except OSError:
            return
        for c in cmds:
            self.event(f"command sent: {c}")
            self.send(c)
            self.wait(2.0)

    # ---------------------------------------------------------------- main loop
    def run(self) -> None:
        with open(os.path.join(self.dir, "monitor.pid"), "w") as f:
            f.write(str(os.getpid()))
        self.event(f"monitor started (pid {os.getpid()}, port {self.port}, sample every {self.every} s)")
        next_sample = 0.0
        down_since: float | None = None
        try:
            while self.running:
                if not self.ser:
                    if self.open():
                        if down_since is not None:
                            self.event(f"USB BACK after {time.monotonic() - down_since:.0f} s")
                        down_since = None
                        self.wait(3.0)  # let the console settle (first command after open can be garbled)
                        next_sample = 0.0
                    else:
                        if down_since is None:
                            down_since = time.monotonic()
                        time.sleep(1.0)
                        continue
                if time.monotonic() >= next_sample:
                    self.sample()
                    next_sample = time.monotonic() + self.every
                self.commands()
                self.pump()
        finally:
            self.event("monitor stopped")
            try:
                os.remove(os.path.join(self.dir, "monitor.pid"))
            except OSError:
                pass

    def stop(self, *_: object) -> None:
        self.running = False


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", required=True)
    ap.add_argument("--dir", required=True, help="output directory (created)")
    ap.add_argument("--every", type=int, default=600, help="seconds between status samples")
    a = ap.parse_args()
    m = Monitor(a.port, a.dir, max(60, a.every))
    signal.signal(signal.SIGTERM, m.stop)
    signal.signal(signal.SIGINT, m.stop)
    m.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
