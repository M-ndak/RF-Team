# Development handover

State at v2.3.1. Read this with [CHANGELOG](CHANGELOG.md) and the [drone-detector README](drone-detector/README.md).

## Goal

Detect drones, DJI first, at 2.4 GHz with an ADALM-Pluto SDR, later on a rover in rough terrain. A missed drone is worse than a false alarm. 5.8 GHz, Raspberry Pi and ROS 2 come later.

## Rules

- Never open reserved recordings while developing. `iqio.splits` decides which are reserved; use only those it marks `dev`.
- Every change gets a CHANGELOG entry, a new `__version__` in `dronedet/__init__.py`, a commit and a tag.
- Run `python tests/selftest.py` before each release. It must end with "All good".
- Before a change to detection rules, score the DroneDetect and NIST development recordings with `tools/regress.py`, and compare after. They are kept on a different computer from the RFUAV files.
- If the alarm rules or their defaults change, raise `RULES` in `app.py` so that old saved parameters are dropped.
- Say what was tested on real recordings and what only on simulated signals.

## Where things are (`drone-detector/`)

| File | Job |
|---|---|
| `app.py`, `web/index.html` | Local web app |
| `native/dronecore.cpp` | C++ burst finder, pattern matcher, channel scan |
| `dronedet/native.py` | Loads the C++ core and lists the channel scans (`SCANS`) |
| `dronedet/detector.py` | DJI patterns (`FPS`), burst naming, alarm tracker |
| `dronedet/engine.py` | Runs blocks through the detector, on several cores |
| `dronedet/rc.py` | Hobby remotes |
| `dronedet/wifi6.py` | Tells DJI's narrow Wi-Fi from Wi-Fi 6 |
| `dronedet/droneid.py`, `wifi.py`, `ble.py`, `remoteid.py` | Decoders |
| `dronedet/live.py` | Pluto and simulated live source |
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

False alarms in v2.0.0: 4 of 90 one-second Bluetooth recordings, 10 of 43 indoor Wi-Fi ones. Not repeated since hobby remotes were added. One snapshot took 150-195 ms on one core before hobby remotes were added.

## Not proven yet

- The Wi-Fi 6 fix was built on simulated Wi-Fi 6. LTE band 40 (2300-2400 MHz, used in India) has the same 15 kHz timing as OcuSync and could leak into the lowest channel; not tested.
- No physical Pluto has been used, only an emulator.
- Hobby remotes, FlySky included, have only been tested on simulated signals.
- DJI O4 drones (Mini 4 Pro and newer) are untested. Assume they can be missed.
- No recordings with strong Wi-Fi interference or at long range were used in development.

## Next steps

0. Collect real false alarms: live, set "What's really there" to "No drone", tick "Save snapshots that alarm", and study the files in `Captures`. Then run the development recordings again to confirm v2.3.0 misses nothing.
1. Run `get_datasets.bat` (about 31 GB; the DJI Mini 4 Pro and FlySky FS-i6X matter most).
2. Check the RFUAV reader on the first real file: sample rate, centre frequency and number type. It was written from the paper's description only.
3. Test the FlySky decoder on the FS-i6X. The target is a DJI Naza flown with a FlySky FS-i6.
4. Test DJI O4 on the Mini 4 Pro and learn its pattern if needed.
5. Add Futaba, FrSky ACCESS, FlySky AFHDS 3, ExpressLRS F500/F1000 and Graupner HoTT.
6. Repeat the false alarm test on the NIST development recordings.
7. ESP32-S3 firmware as a continuous Wi-Fi listener, and its link to the app.
