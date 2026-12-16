#!/usr/bin/env python3
"""Summarise a soak run recorded by tools/soak_monitor.py.

Prints: time covered, firmware, restarts (with the tracker's reason and "last moments"),
USB losses, time online / MQTT connected (from the samples), heap and stack minimums and
their trend (a falling free-heap floor over days = a leak), recovery / error events, and a
verdict line. Read-only; plain Python, no dependencies.

Usage: python3 tools/soak_report.py soak-logs/2026-12-17
"""

from __future__ import annotations

import csv
import datetime as dt
import os
import sys


def parse_time(s: str) -> dt.datetime:
    return dt.datetime.fromisoformat(s)


def fmt_span(seconds: float) -> str:
    seconds = int(seconds)
    d, rem = divmod(seconds, 86400)
    h, rem = divmod(rem, 3600)
    m = rem // 60
    return (f"{d} d " if d else "") + f"{h} h {m} min"


def main(path: str) -> int:
    samples_path = os.path.join(path, "samples.csv")
    events_path = os.path.join(path, "events.log")
    if not os.path.exists(samples_path):
        print(f"no samples.csv in {path}")
        return 1
    with open(samples_path, newline="") as f:
        rows = [r for r in csv.DictReader(f) if r.get("boot")]
    events = open(events_path, encoding="utf-8").read().splitlines() if os.path.exists(events_path) else []
    running = os.path.exists(os.path.join(path, "monitor.pid"))

    if not rows:
        print("no samples yet")
        return 0
    t0, t1 = parse_time(rows[0]["host_time"]), parse_time(rows[-1]["host_time"])
    span = (t1 - t0).total_seconds()
    print(f"Soak {path}  ({'monitor running' if running else 'monitor stopped'})")
    print(f"  covered   {t0:%Y-%m-%d %H:%M} -> {t1:%Y-%m-%d %H:%M}  ({fmt_span(span)}, {len(rows)} samples)")
    fws = sorted({f"{r['fw']} ({r['build']})" for r in rows})
    print(f"  firmware  {', '.join(fws)}")

    restarts = [e for e in events if "RESTART detected" in e]
    usb_gone = [e for e in events if "USB GONE" in e]
    before = [e for e in events if "before this reset" in e]
    rtc_kept = [e for e in events if "RTC RAM kept" in e]
    errors = [e for e in events if " E [" in e]
    watchdog = [e for e in events if "[EVT] watchdog" in e]
    print(f"\nRestarts: {len(restarts)}   USB losses: {len(usb_gone)}")
    for e in restarts:
        print("  " + e)
    if before:
        print("  last moments reported by the tracker:")
        for e in before:
            print("    " + e.split("before this reset: ", 1)[-1][:200])
    if rtc_kept:
        print(f"  {len(rtc_kept)} power-on reset(s) WITHOUT a real power loss (supply dip / EN-pin pulse)")

    online = sum(1 for r in rows if r.get("net") == "online")
    mqtt = sum(1 for r in rows if r.get("mqtt") == "CONNECTED")
    print(f"\nConnectivity (share of samples): online {100 * online / len(rows):.1f} %, "
          f"MQTT connected {100 * mqtt / len(rows):.1f} %")
    fails = [int(r["mqtt_fails"]) for r in rows if r.get("mqtt_fails")]
    if fails:
        print(f"  MQTT connect failures (counter, per boot): max {max(fails)}")
    polled = [r for r in rows if (r.get("uart_polled") not in ("", "0")) or (r.get("can_polled") not in ("", "0"))]
    print(f"  event-driven waits fell back to polling in {len(polled)} samples")
    wf = [int(r["msleep_fail"]) for r in rows if r.get("msleep_fail")]
    if wf:
        print(f"  modem wake failures (per boot): max {max(wf)}")

    def ints(key: str) -> list[int]:
        return [int(r[key]) for r in rows if r.get(key)]

    heap_min, heap_free, stack = ints("heap_min"), ints("heap_free"), ints("stack_min")
    if heap_free:
        n = max(1, len(heap_free) // 4)
        first, last = sum(heap_free[:n]) / n, sum(heap_free[-n:]) / n
        print(f"\nMemory: internal free now {heap_free[-1]} B, lowest ever {min(heap_min)} B")
        print(f"  free heap trend: first quarter avg {first:.0f} B -> last quarter avg {last:.0f} B "
              f"({last - first:+.0f} B)")
    if stack:
        low = min((int(r["stack_min"]), r["stack_min_task"]) for r in rows if r.get("stack_min"))
        print(f"  smallest stack margin: {low[0]} B ({low[1]})")
    q = ints("q_flash")
    if q:
        print(f"  offline queue: max {max(q)} records waiting in flash")

    print(f"\nTracker errors logged: {len(errors)}   recovery (watchdog) events: {len(watchdog)}")
    for e in (errors + watchdog)[-10:]:
        print("  " + e[:200])

    unexplained = len(restarts)
    verdict = "PASS so far" if unexplained == 0 and heap_free and min(heap_min) > 40000 else "CHECK"
    print(f"\nVerdict: {verdict} - {unexplained} restart(s) in {fmt_span(span)}"
          + ("" if span >= 7 * 86400 else f"; target is 7 days ({fmt_span(7 * 86400 - span)} to go)"))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "soak-logs"))
