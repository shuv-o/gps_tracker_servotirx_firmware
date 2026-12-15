# Servotrix tracker - status LED user manual

The tracker has one multi-colour **status LED** (plus two modem LEDs, see *The three LEDs on the board*). It tells you what the tracker is doing,
without a laptop or the app. Firmware 1.1.3 and later.

**How to read it:** the **colour** tells you the area, and the **rhythm** tells you the detail.

| colour | area |
|---|---|
| 🟢 green | working |
| 🔵 blue | working, but not added to an account yet |
| 🩵 cyan | connecting to the Servotrix server |
| 🟡 yellow | mobile network or SIM operator. Usually temporary: positions are **stored and sent later**. |
| 🔴 red | needs attention |
| 🟣 purple | firmware update |
| ⚪ white | starting |

| rhythm | looks like |
|---|---|
| **solid** | stays on |
| **N blinks** | N short flashes, then about 3 s dark, repeating every 4 s. Count the flashes. |
| **slow blink** | 1 s on, 1 s off |
| **fast flashing** | about 5 flashes per second |
| **flash every 5 s** | one short flash, then 5 s dark (power saving) |

## All patterns

When more than one thing applies, the LED shows the condition highest in this list.

| # | LED | meaning | what to do |
|---|---|---|---|
| 1 | 🟣 **purple, fast flashing** | Installing a firmware update. | **Do not disconnect power.** It takes a few minutes, then the tracker restarts. |
| 2 | 🔴 **red, 3 blinks** | **Safe mode:** the tracker restarted abnormally several times and is running in safe mode. | Contact service. The tracker stays reachable so it can be repaired remotely. |
| 3 | 🔴 **red, solid** | **Immobilizer engaged:** the engine cannot start. | Release it from the app (an organization admin). |
| 4 | 🔴 **red, slow blink** | **Immobilizer requested:** it engages once the vehicle has stood still for 10 s. It never cuts a moving vehicle. | Cancel it in the app if this was a mistake. |
| 5 | 🟡 **yellow, 3 blinks** | **The operator blocks mobile data.** The SIM has no active data package, or the operator redirects to a recharge page. | Recharge the SIM or activate a data package. The tracker reconnects by itself. |
| 6 | 🔴 **red, 1 blink** | **SIM problem:** the SIM card is missing, not seated well, PIN-locked or rejected. | Switch off, re-seat the SIM, check it in a phone. If it has a PIN, set it with `config set sim_pin` or remove the PIN. |
| 7 | 🟡 **yellow, solid** | **No mobile network, recovering:** the tracker is resetting the modem step by step. | Usually coverage (basement, rural area). Wait. If it stays for hours, check the antenna and the operator. |
| 8 | 🟡 **yellow, 2 blinks** | Network found, opening the **data connection**. | Normal for a few seconds. If it stays, check the APN (`config set apn`). |
| 9 | 🟡 **yellow, 1 blink** | **Searching for the mobile network.** | Normal after power-on, up to about a minute (longer on 2G). If it stays, check the antenna and coverage. |
| 10 | 🔴 **red, 2 blinks** | **The server refuses the tracker's login** (3 failed attempts in a row). | Device password wrong or changed, or the device suspended or retired in the portal. Check the device in the console. A remote password change rolls back by itself. |
| 11 | 🩵 **cyan, 1 blink** | Mobile data is up, **connecting to the server**. | Normal for a few seconds. |
| 12 | 🔵 **blue, slow blink** | Online, **not added to an account yet**. | Scan the tracker's QR code in the app or portal ("Add tracker"). |
| 13 | 🟢 **green, flash every 5 s** | Online, **vehicle parked** (ignition off): power-saving mode. | Nothing to do: all good. |
| 14 | 🟢 **green, solid** | Online with a **GPS fix**. | Nothing to do: all good. |
| 15 | 🟢 **green, 2 blinks** | Online, **no GPS**: the position comes from mobile or Wi-Fi networks (less precise). | Normal indoors or underground. Outdoors for long, check the GPS antenna. |
| 16 | 🟢 **green, 1 blink** | Online, **searching for GPS satellites**. | Normal for a minute after power-on or in a garage. |
| - | ⚪ **dim white** | Starting up (first second). | - |
| - | **red, green, blue, white** in turn (about 1 s) | **Lamp test** at power-on: the LED works. | - |
| - | **dark** | No power, or the LED is switched off (`led_bright 0`). | Check the power, or the setting. |

### A normal start
Lamp test → yellow 1 blink (searching) → yellow 2 blinks → cyan → **green**, or **blue** if not added
to an account yet. This takes about 10-60 s on 4G and up to a few minutes on 2G.

## The three LEDs on the board

Nabil-V0.3 boards have three LEDs:

| LED | colour | meaning |
|---|---|---|
| **status LED** | multi-colour | the patterns above (set by the tracker's firmware) |
| **modem STATUS** | red | **on** = the mobile modem has power and is running; **off** = modem off (normal only for a moment while it restarts) |
| **modem NET** | green | the modem's own network light: **always on** = searching for the network · **slow blink** (0.8 s on / 0.8 s off) = registered on 2G · **fast blink** (0.2 s on / 0.2 s off) = registered on 4G, or data on 2G · **off** = modem off or asleep (parked, power saving) |

The modem LEDs are driven by the modem itself, not by the tracker's firmware. The portal
reproduces the NET LED from the network state, following SIMCom's rules for the A7672.

## Live view in the portal

Since firmware 1.1.17 the tracker reports the LEDs **whenever they change**, and the portal
draws all three with their real colour and rhythm, plus the meaning:

- **Console** (support staff): device page → *Board LEDs*.
- **Fleet portal** (owner): vehicle → *Live* → *Board LEDs*.

Updates arrive within a few seconds of a change. A state that lasts less than about a
second is not reported, and the tracker sends at most one update every 3 s. If the tracker
is offline, the panel shows the last known state and says how old it is. One exception, for
privacy: the switches among the green patterns (parked, GPS fix, network position, searching for
GPS) and the NET LED going dark while the modem sleeps show up only with the next other
change or the next 5-minute report - the exact moment the ignition goes on or off is driving data and
stays end-to-end encrypted. As in the health
report, the immobilizer state is never in it.

## Settings and commands

On the USB console:

| | |
|---|---|
| `led` | the pattern the LED shows now and its meaning, e.g. `LED green solid (online_fix): online with a GPS fix - all good` |
| `led test` | lamp test: red, green, blue, white |
| `config set led_bright <0-255>` | brightness, default 40. **0 = LED off**, for a hidden installation, so a thief does not spot the tracker. |

`led test` and `config set led_bright` also work as remote operator commands. `led` with no
argument needs an account member's encrypted command, because it can show the immobilizer state.

## Support (portal console)

The device page in the Servotrix console shows the *Board LEDs* panel: all three LEDs, live,
with their meaning (firmware 1.1.17 or later; older firmware shows only the status LED,
from the 5-minute health report). Support staff can then compare it with what the customer
describes.

For privacy the immobilizer state is never in that report. With the immobilizer engaged, the console shows the pattern the LED would have without it.

---
Technical reference: `src/drivers/led_logic.h` (language and priorities, host test
`test/led_host`), `src/drivers/status_led.*` (driver), `docs/MQTT_PROTOCOL.md` (`health.led`).
