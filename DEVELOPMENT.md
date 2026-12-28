# Development handover

State at v3.1.0. Read this with [CHANGELOG](CHANGELOG.md) and the [drone-detector README](drone-detector/README.md).

## Goal

Detect drones, DJI first, at 2.4 GHz with an ADALM-Pluto SDR, later on a rover in rough terrain. A missed drone is worse than a false alarm. 5.8 GHz, Raspberry Pi and ROS 2 come later.

## Rules

- Never open reserved recordings while developing. `iqio.splits` decides which are reserved; use only those it marks `dev`.
- Every change gets a CHANGELOG entry, a new `__version__` in `dronedet/__init__.py`, a commit and a tag.
- Run `python tests/selftest.py` (about 5 minutes) and `python tests/guitest.py` (about 1 minute) before each release. Both must end with "All good".
- Before a change to detection rules, score the DroneDetect and NIST development recordings with `tools/regress.py`, and compare after. They are kept on a different computer from the RFUAV files.
- If the alarm rules or their defaults change, raise `RULES` in `dronedet/session.py` so that old saved parameters are dropped.
- Say what was tested on real recordings and what only on simulated signals.

## Where things are (`drone-detector/`)

| File | Job |
|---|---|
| `app.py`, `dronedet/gui.py` | Desktop window (Qt). It only shows what `session.py` holds |
| `dronedet/session.py` | Playing, live runs, logs, accuracy test, settings. No window needed |
| `native/dronecore.cpp` | C++ burst finder, pattern matcher, channel scan |
| `dronedet/native.py` | Loads the C++ core and lists the channel scans (`SCANS`) |
| `dronedet/detector.py` | DJI patterns (`FPS`), burst naming, alarm tracker |
| `dronedet/engine.py` | Runs blocks through the detector, on several cores |
| `dronedet/rc.py` | Hobby remotes |
| `dronedet/zigbee.py` | IEEE 802.15.4 frames: JR, Radiolink, Yuneec remotes |
| `dronedet/mobile.py` | 5G mast and receiver overload tests |
| `dronedet/links.py` | ExpressLRS search below the noise, its FLRC modes, analog video |
| `dronedet/pcradio.py`, `esp32/wifi_listener` | PC Wi-Fi, PC Bluetooth and an ESP32 as extra radios |
| `dronedet/wifi6.py` | Tells DJI's narrow Wi-Fi from Wi-Fi 6 |
| `dronedet/droneid.py`, `wifi.py`, `ble.py`, `remoteid.py` | Decoders |
| `dronedet/live.py` | Pluto and simulated live source, channel plan, staying on a noticed channel |
| `dronedet/params.py` | Parameters and ready-made settings |
| `dronedet/iqio.py` | Reads recordings, labels, reserved-data rule |

After changing `dronecore.cpp`, rebuild both files. Without that, the old core keeps running.

- Linux or WSL: `sh native/build.sh` (needs `g++`)
- Windows DLL, from Linux or WSL: `sh native/build.sh windows` (needs `mingw-w64`)

If a struct or function signature changes, raise the version in both `dronecore.cpp` and `native.py`.

## Measured so far

Pluto-style 50 ms snapshots on development recordings:

| Drone | Snapshots with a match |
|---|---|
| Mavic Mini | 72 of 72 |
| Mavic Pro | 70 of 72 |
| Mavic 2 Pro | 69 of 72 |
| Air 2S | 160 of 180 |
| Inspire 2 | 55 of 72 |

Whole development recordings, v2.3.1 against v3.0.0 (72 NIST captures, all DroneDetect and RFUAV development files):

| Set | Recordings with an alarm, v2.3.1 | v3.0.0 |
|---|---|---|
| DroneDetect (drones) | 49 of 49 | 49 of 49 |
| RFUAV (drones and remotes) | 35 of 55 | 54 of 55 |
| NIST (no drone) | 3 of 72 | 3 of 72 |

One 50 ms snapshot takes about 390 ms on one core of the cloud test machine, the same as v2.4.2.

v3.0.1 removes the 3 NIST alarms. Checked by rerunning those 3 and every development recording in which the changed rule had played a part (22 more): no drone recording lost a single alarmed window.

## Not proven yet

- The window passes its test on one Windows 11 PC (Python 3.14) and on Linux. A person has not worked with it yet.
- The three extra radios have only been tested on made-up data. The ESP32 sketch compiles for a plain ESP32.
- The new channel plan and staying on a channel have not run on a physical Pluto.
- The Wi-Fi 6 fix was built on simulated Wi-Fi 6. LTE band 40 (2300-2400 MHz, used in India) has the same 15 kHz timing as OcuSync and could leak into the lowest channel; not tested.
- Remotes tested on generated signals only are listed under Limits in the drone-detector README.
- No recordings with strong Wi-Fi interference or at long range were used in development.

## Next steps

1. Live run on the Pluto with v3.0.0: check the edges of the band and that staying on a channel works.
2. Flash the ESP32 and tick the PC radios. Compare what each one reads with the Pluto.
3. Collect real false alarms: live, set "Really there" to "No drone", tick "Save snapshots that alarm", and study the files in `Captures`.
4. Fly a DJI drone that sends open DroneID (Mini 3, Air 2S) and compare the position with the DJI app.
5. Record a DJI DT7, a Graupner and an analog video transmitter, if any can be borrowed. Their decoders are missing or untested on real signals.
6. Raspberry Pi speed, motor noise, antenna and direction finding on the rover.
