# Changelog

Versions follow [semantic versioning](https://semver.org). Each one is a git tag.

## v1.2.1 (2026-12-24)

### Added
- `make_example.py`, which writes a made-up Remote ID recording to try in the app
- Self test against Remote ID frames built by the official Open Drone ID library

### Fixed
- Bluetooth Remote ID from one drone was split into several entries

## v1.2.0 (2026-12-24)

### Added
- Decoded IDs tab: DroneID, drone MAC address and Remote ID, each shown as decoded or not decoded, for the recording being played, for each drone in the accuracy test, and for every recording tested
- The likely reason next to "not decoded"
- The same three columns in the results CSV

## v1.1.0 (2026-12-24)

### Added
- Live reception from an ADALM-Pluto, scanning 2404-2484 MHz or staying on one channel
- Simulated Pluto that replays a recording as if live
- Alarm log with start and end times, a too-strong-signal warning, and live accuracy when you say what is really there
- `install_pluto.bat`, which pins the Python driver that matches libiio 0.x

### Known limits
- Tested with Analog Devices' Pluto emulator, not yet with a physical Pluto
- Received in snapshots because of USB 2.0, so short events can be missed

## v1.0.0 (2026-12-23)

### Added
- Fingerprints for DJI Lightbridge (Inspire 2) and 5/10 MHz Wi-Fi (Mavic Mini), plus one custom slot
- DroneID search on DJI's known channels, which finds broadcasts the burst finder misses
- Alarm on sustained traffic from a drone maker's MAC address, and a 2 s hold after a decoded ID
- Live accuracy during playback, and an Accuracy tab that updates with every window
- Features tab with 19 measurements per signal, and CSV export of every burst
- Reserved test recordings that were not opened during development
- "Possible drone" banner state

### Changed
- Work runs on several CPU cores. A 2 s DroneDetect file took 12 s instead of 28 s on 4 cores
- `scs_khz` and `cp_ratio` became `custom_scs_khz` and `custom_cp_ratio`

### Test results (development recordings)
- DroneDetect: 24 of 24 files alarmed (Inspire 2, Mavic Mini, Mavic Pro, Mavic 2 Pro; takes 00 and 01)
- NIST: 0 false alarms in 86 s

### Known limits
- In flight the Mavic 2 Pro is caught only through DroneID in these recordings, so the alarm can start late
- Phantom 4 is untested

## v0.1.0 (2026-12-23)

First beta: OcuSync fingerprint, DroneID, Wi-Fi MAC and Remote ID decoders, browser test bench, self test.
