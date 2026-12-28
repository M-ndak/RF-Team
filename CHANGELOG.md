# Changelog

Versions follow [semantic versioning](https://semver.org). Each one is a git tag.

## v3.1.0 (2026-12-29)

More remotes, checked on real recordings, and no more mistaking a 5G mast for a drone.

### Added
- FLRC, the fast mode of the SX1280 radio, is recognised by its fixed marker bits instead of by timing. Covers Skydroid H12 and T10, SIYI FT24, Yunzhuo H12, FlySky AFHDS 3 and ExpressLRS F500/F1000, and shows the transmitter's own 32-bit code
- IEEE 802.15.4 remotes, read with checksum and ID: JR DMSS, Radiolink AT9S Pro and AT10 II, Yuneec Typhoon H. Home Zigbee is told apart by its channels: it never hops
- WFLY ET10 and ET16S with ID, SIYI MK15 and MK32, RadioMaster TX16S (38.4 kb/s mode)
- 5G phone masts share O4's 30 kHz timing. They are now recognised by the 5G sync sequence and dropped, and so are copies made by an overloaded receiver. New setting `mast_reject`

### Fixed
- Very strong, close narrow signals were thrown out as too wide. This hid nearby FrSky remotes
- Walkera DEVO remotes were never found: a real one sends its start code differently from what the rule expected

### Changed
- "DJI OcuSync" is now "OcuSync type (DJI, Autel, Herelink)", because Autel, Herelink and Yunzhuo links have the same timing
- Alarm rules changed, so saved settings go back to their defaults once

### Looks of 50 ms with a detection, new RFUAV models, on the six scan channels

The new rules were built on these same recordings, so expect less on other units. Most misses are looks at a channel the remote was not using at that moment.

| Model | v3.0.1 | v3.1.0 |
|---|---|---|
| SIYI MK32 | 8/36 | 27/36 |
| SIYI MK15 | 7/36 | 13/36 |
| SIYI FT24 | 0/36 | 14/36 |
| SKYDROID H12 | 0/30 | 18/30 |
| SKYDROID T10 | 0/30 | 12/30 |
| YUNZHUO H12 | 12/36 | 22/36 |
| YUNZHUO H16 | 24/36 | 24/36 |
| YUNZHUO H30 | 24/36 | 26/36 |
| WFLY ET16S | 2/36 | 35/36 |
| WFLY ET10 | 0/36 | 35/36 |
| WFLY WFT09SII | 18/24 | 18/24 |
| Radiolink AT9S Pro | 3/36 | 25/36 |
| Radiolink AT10 II | 1/36 | 16/36 |
| JR PROPO XG14 | 4/36 | 29/36 |
| JR PROPO XG7 | 3/36 | 20/36 |
| RadioMaster BOXER | 7/36 | 23/36 |
| RadioMaster TX16S | 2/36 | 13/36 |
| JUMPER TProV2 | 6/36 | 27/36 |
| FRSKY X9DP2019 | 5/36 | 14/36 |
| DEVENTION DEVO | 0/36 | 24/36 |
| Herelink Hx4 | 24/36 | 24/36 |

No drone in the older recordings lost a detection. 74 NIST development recordings without a drone: no alarm.

## v3.0.1 (2026-12-27)

### Fixed
- False "DJI OcuSync 2 control" alarms from Wi-Fi and Bluetooth, also on the Parrot Disco. The link must now contain DJI's exact sync sequence, not only the right timing. This was the cause of all 3 false alarms in the development recordings; none of them alarms now, and no drone recording lost an alarm
- DroneID altitude and height were converted wrongly. Altitude is sent in whole metres and height in tenths of a metre, not in feet
- The Alarm log tab stayed empty when playing recordings. It now covers them, keeps its list between recordings, and notes drones that join a running alarm
- The Signals table called a single chance match DRONE. It now says so only if that signal met the alarm rule itself

## v3.0.0 (2026-12-26)

A desktop app instead of a web page, full DroneID flight data, and the 2.4 GHz gaps that could be closed. New detectors were added beside the old ones; no old threshold changed.

### Added
- Desktop window (Qt). Nothing runs in the browser any more
- RF spectrum tab: live spectrum and waterfall for the whole band or one channel, with max hold, average, channel markers and detections
- Decoded IDs tab: position, altitude, height, heading, direction of travel, speeds, climb rate, pilot and home position, GPS time and a map of the path. Positions are logged to `results/drone_positions.csv`
- Remotes: Futaba T-FHSS Air (T10J), S-FHSS and T-FHSS surface, FrSky ACCESS with ID and checksum, Graupner HoTT, Walkera DEVO family, ExpressLRS F500/F1000
- Analog PAL and NTSC video
- Remote ID over Bluetooth Long Range, the French Wi-Fi beacon, and the full fields of DJI's Wi-Fi beacon
- ExpressLRS is searched for on every channel without needing a visible burst, which finds it 6 to 9 dB weaker
- Live: a channel where something drone-like was heard gets every second snapshot for about 8 s
- The computer's own Wi-Fi and Bluetooth and an ESP32 can listen all the time, with or without a Pluto
- More drone makers' addresses and network names

### Changed
- Channel plan: the first centre moved from 2413.2 to 2410.6 MHz and each view is 19 MHz wide. It now takes in all three Bluetooth advertising channels
- While a channel gets extra snapshots, a live alarm is held twice as long
- `run_app.bat` installs four more packages the first time (Qt, pyqtgraph, pyserial, bleak)

### Fixed
- DroneID speeds are in m/s. The heading was read but never shown
- Encrypted O4 DroneID showed made-up serial numbers. It is now labelled encrypted
- 802.11g/a frames were only read on Wi-Fi channels 1, 6 and 11. All 13 now work

### Removed
- The web page and its local server

### Whole development recordings with an alarm

| Set | v2.3.1 | v3.0.0 |
|---|---|---|
| DroneDetect (drones) | 49 of 49 | 49 of 49 |
| RFUAV (drones and remotes) | 35 of 55 | 54 of 55 |
| NIST (no drone) | 3 of 72 | 3 of 72 |

NIST: 72 development captures, the same three alarms in both versions. The gain on RFUAV includes what v2.4.0 added.

### Not tested yet
- The three extra radios with real signals, and the new channel plan on a physical Pluto
- S-FHSS, T-FHSS surface, HoTT, Walkera, F500/F1000, analog video, Bluetooth Long Range and the French beacon on real signals; only generated ones

## v2.4.2 (2026-12-24)

### Fixed
- v2.4.1 was wrong to silence Bluetooth advertisements from drone makers. The device behind those alarms names itself as a DJI Air 3S, so they were correct. They raise the alarm again
- Ordinary Wi-Fi was sometimes reported as a 10 MHz drone Wi-Fi link. The match is now dropped if the burst repeats after 3.2 us (ordinary) rather than 6.4 us. Seen in a live snapshot

### Added
- The Bluetooth name of a device is shown, such as DJI-AIR3S-1A2B
- `known_devices.txt`: your own devices' MAC addresses. They are listed but raise no alarm by address

### Known problem
- Live snapshots also hold OcuSync matches that could not be confirmed as either a drone or a false alarm

## v2.4.1 (2026-12-24)

### Changed
- A Bluetooth advertisement from a drone maker's address no longer raises the alarm by itself. It is still listed, with its address. In one live log, 31 of 77 alarms had no radio-link evidence and listed such a device. `ble_mac_alarms` brings the old behaviour back. Remote ID over Bluetooth is unchanged
- Drone-maker entries show their MAC address
- At most 4 worker processes by default, each with one maths thread

### Fixed
- Accuracy test: with too little memory every file failed ("paging file is too small"). It now carries on in one process

### Not tested yet
- The memory fix on the Windows laptop that showed the error
- The Bluetooth change on DroneDetect and NIST

## v2.4.0 (2026-12-24)

Newer drones and remotes. New rules were added beside the old ones; no old threshold changed.

### Added
- DJI OcuSync 4 (30 kHz spacing), with a check that the match is a real cyclic prefix and not a frequency sweep
- Futaba (T14SG, T16IZ, T18SZ), FlySky AFHDS 3 (EL18) and FrSky X20R, by headers measured from recordings

### Snapshots with a detection, of 24 (RFUAV development files)

| Recording | v2.3.1 | v2.4.0 |
|---|---|---|
| DJI Mini 4 Pro | 1 | 24 |
| FlySky EL18 | 0 | 24 |
| Futaba T14SG | 9 | 23 |
| Futaba T16IZ | 0 | 23 |
| Futaba T18SZ | 0 | 22 |
| FrSky X20R | 0 | 9 |
| Futaba T10J | 0 | 0 |

Mini 3, FrSky X14, FlySky FS-i6X and NV14, and Jumper T14 are unchanged.

### Read before trusting this
- The new rules were built from these same recordings, so the numbers above are optimistic. Reserved files were not opened
- EL18 and X20R come from one radio each
- DroneDetect and NIST were not available: run `tools/regress.py` on the computer that has them
- Not tried live on the Pluto
- Without the compiled core, the Mavic 2 self test fails, in v2.3.1 too

## v2.3.1 (2026-12-24)

No detection rule or threshold changed.

### Fixed
- Live, automatic gain: the Pluto's own "slow attack" loop raised the gain between bursts, so strong bursts clipped. The app now sets the gain itself, fixed during each snapshot and remembered for each channel. A clipped snapshot is received again at lower gain
- RFUAV split: with one folder per video bandwidth (Mini 3), all 10 MHz files were development and all 20 MHz files reserved. The split is now made inside each folder. No RFUAV recording had been used for a detection rule

### Added
- `tools/regress.py`, which scores the development recordings and compares with an earlier version's scores

### Not tested yet
- The new gain control has only run against a stand-in in the self test, not a physical Pluto

## v2.3.0 (2026-12-24)

Fewer false alarms on busy indoor Wi-Fi.

### Fixed
- Wi-Fi 6 was reported as a DJI 5 MHz Wi-Fi link. With its longest guard interval it has exactly the same symbol timing. `dronedet/wifi6.py` now checks for the empty tone in the middle and the quiet neighbours that only the DJI signal has
- Slices of wide Wi-Fi bursts were sometimes reported as a Mavic 2 control link

### Changed
- One match alone is listed as possible. An alarm needs two matches of the same pattern within two passes over the channels (`alarm_min_bursts`, `pool_n`). A decoded identity or a packet with a valid checksum still needs only one
- Saved parameters are dropped once because the alarm rules changed

### Added
- Live: "Save snapshots that alarm" writes the raw signal behind each alarm to `Captures` in the datasets folder
- Parameter `wifi_reject`

### Measured
- Simulated Wi-Fi 6 with the long guard interval: false hits in 0 of 42 snapshots, before 42 of 42
- Real Mavic Mini clip, also with noise added: 1 of 105 matches wrongly thrown out
- Several real drone clips mixed together were each still recognised, also under Wi-Fi 6
- The full development recordings have not been run again with these rules, and no real Wi-Fi 6 recording has been tested

## v2.2.0 (2026-12-24)

### Added
- `get_datasets.bat` downloads and unpacks 12 RFUAV recordings made in the 2.4 GHz band (about 31 GB): DJI Mini 4 Pro and Mini 3, FlySky, Futaba, FrSky and a Jumper T14
- Reader for RFUAV recordings: 100 MS/s float32 IQ, with sample rate and centre frequency taken from the XML file beside them
- Reserved rule for RFUAV: the first half of each model's files, by name, is for development, the rest is reserved

### Not tested yet
- The reader has only been run on a made-up file in the format the paper describes. No detection rule has been changed from RFUAV data yet

## v2.1.1 (2026-12-24)

### Fixed
- ExpressLRS at 50 Hz was missed: its slow sweeps were cut into many short bursts. Neighbouring pieces are now joined before the check

## v2.1.0 (2026-12-24)

### Added
- Hobby remote controls (`dronedet/rc.py`): FlySky AFHDS and AFHDS 2A, Spektrum DSM2/DSMX, FrSky D8 and D16, ExpressLRS 2.4 GHz (LoRa modes), Hubsan, Syma X and X5C, V2x2, and toys built on the XN297 chip. Transmitter IDs are shown where the protocol has one
- A finder for signals too narrow for the main burst finder (FrSky)
- "Hobby remote" on the Decoded IDs tab and in the CSV
- Parameters `dec_rc`, `rc_alarms` and `rc_max_per_block`

### Measured
- Simulated signals only: no recording of a real hobby remote has been tested yet. V2x2 and Syma X5C have not been simulated either
- No false remote in 30,000 simulated Bluetooth, QPSK, tone and sweep bursts, or in the ten real development clips
- About 10% more processing time

## v2.0.1 (2026-12-24)

### Fixed
- Never miss mode needed 8 frames from a drone's MAC address inside one 50 ms live snapshot, so a quiet Wi-Fi drone that only sends beacons never raised an alarm. One frame is now enough
- Saved parameters are dropped once so the new value takes effect

## v2.0.0 (2026-12-24)

Built so that DJI drones are not missed, at the price of more false alarms.

### Added
- Signal core in C++ (`native/dronecore.cpp`): burst finder, pattern matcher, noise floor, DroneID sync search, Wi-Fi Viterbi decoder. Ready-built for Windows and Linux on x64; `native/build.sh` builds it for other machines. Without it the app falls back to Python
- Channel scan: slides DJI's patterns along every channel, so a burst no longer has to stand out from the noise
- Mavic 2 control link pattern (one 69 us symbol sent twice, 346.35 us apart). It was seen before but not recognised
- Ready-made settings: Never miss (default), Balanced, Few false alarms
- `hold_n`, which keeps the alarm on between bursts

### Changed
- One matching burst is now enough for an alarm. Before, it took three in two of three windows
- Live alarms are decided after every snapshot instead of after a full pass over the channels
- Parameters saved by older versions are dropped once, because the alarm rules changed

### Measured on development recordings (reserved ones were not opened)
- Every DroneDetect development recording raised an alarm
- Mavic 2 Pro hovering or flying: 45 of 48 Pluto-style 50 ms snapshots matched, up from 1 of 57
- False alarms: 4 of 90 one-second Bluetooth recordings, 10 of 43 indoor Wi-Fi recordings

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
