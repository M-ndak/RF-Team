# Drone detector test bench

Detects drones, above all DJI, at 2.4 GHz, live from an ADALM-Pluto SDR or from raw IQ recordings. See [CHANGELOG](../CHANGELOG.md) for versions.

## Run

Double-click `run_app.bat` (needs Python 3.10+). A page opens at http://127.0.0.1:8737. Nothing leaves the computer.

| Tab | What it does |
|---|---|
| Playback | Spectrum, alarm, live accuracy, candidates with reasons, decoded identities |
| Accuracy | Scores many recordings, updating with every 200 ms window. Alarm rule sliders re-score at once |
| Decoded IDs | DroneID, drone MAC address and Remote ID: decoded or not, per drone and per recording |
| Features | 19 measurements for each signal, and a CSV of every burst |

`python tools/regress.py "D:\Drone Datasets" baseline.json` scores the development recordings; add `--compare baseline.json` after a change to see what got worse.

`python make_example.py "D:\Drone Datasets\Examples"` writes a made-up Remote ID recording to try.

Other commands: `python tests/selftest.py` checks everything. `python find_fingerprint.py "file.dat"` learns the symbol pattern of a drone the detector misses; put the result in `custom_scs_khz` and `custom_cp_ratio`.

## Live from a Pluto

1. Install the [USB driver](https://github.com/analogdevicesinc/plutosdr-m2k-drivers-win/releases/latest) and the libiio **0.x** Windows setup `.exe` from [libiio releases](https://github.com/analogdevicesinc/libiio/releases).
2. Run `run_app.bat` once, then `install_pluto.bat`.
3. Plug the Pluto into its middle USB port. In the app choose **Live Pluto**, press **Test**, then **Start live**.

No Pluto yet? Tick **Simulate** to replay a recording as if it were live, with the same tuning, bandwidth and gaps.

| Setting | Meaning |
|---|---|
| Channels | Scan hops over six centres covering 2404-2484 MHz. Stay on one listens to a single 18 MHz slice more often |
| Gain | Tick **Automatic**: the app sets it for each channel, between 0 and 64 dB. By hand, try 30-40 dB next to a laptop, phone or router, and 50-60 dB outdoors away from them |
| Snapshot | Length of each gap-free capture |
| Save snapshots that alarm | Keeps the raw signal behind each alarm in `Captures`, so a false alarm can be replayed and studied |
| What's really there | Tell the app, and it scores its accuracy live |

USB 2.0 can't carry 20 MS/s continuously, so the Pluto is received in snapshots, roughly a quarter to a third of the time. Every snapshot gives a decision, and an alarm is held for two passes over the channels. Alarm start and end times go to `results/live_log.csv`. The app only receives; it never transmits.

The driver code was tested with Analog Devices' iio-emu Pluto emulator, not yet with a physical Pluto.

## Reserved test data

Choose **Reserved** on the Accuracy tab for an honest score. The rule is in `iqio.splits`.

| Set | Development (seen) | Reserved (never opened) |
|---|---|---|
| DroneDetect | Bluetooth folder: all Air 2S and Disco; takes 00 and 01 of Inspire 2, Mavic Mini, Mavic Pro, Mavic 2 | Everything else: takes 02-04 of those four, all Phantom 4, and the whole CLEAN, WIFI and BOTH folders |
| NIST | First 90 captures of each file | Last 90 of each file |
| RFUAV | First half of each model's files, by name | The rest |

If you tune parameters on the reserved set, it stops being a fair test.

## Datasets

| Set | Counts as | Notes |
|---|---|---|
| DroneDetect | drone | Read straight from the `.zip`. Don't unpack it: 66 GB becomes about 375 GB. A `.zip` still downloading works too, for the files already complete |
| NIST Wi-Fi/Bluetooth | no drone | `.h5` files |
| RFUAV | drone | Run `get_datasets.bat`. Saved to `RFUAV\<model>` in the datasets folder. Needs 7-Zip. Mavic 3 Pro, Avata 2 and FPV Combo are left out because they were recorded at 5.8 GHz |
| Anything else | by name | Put `drone`/`dji` or `nodrone`/`background` in the name, and the rate and centre like `_20MSps_2437MHz`. Types: .cf32 .dat .cs16 .iq .bin .cs8 .cu8 .sigmf-data |

## How it decides

1. **Burst finder**: spectrogram, noise floor per frequency, energy above it.
2. **Fingerprint**: OFDM symbols start with a copy of their own end. The detector folds each burst at a known drone symbol length and measures the match, then repeats at wrong lengths. A burst counts only if the right one clearly wins.
3. **Channel scan**: the same test slid along every channel, whether or not a burst is visible. The main protection against misses.
4. **Weak-signal scan**: the same test averaged over 20 ms, for steady OcuSync video below the noise.
5. **DroneID search**: a matched filter on DJI's known DroneID channels.
6. **Hobby remotes**: each narrow burst is checked for the fixed bit patterns of FlySky, Spektrum, FrSky, ExpressLRS, Futaba, Hubsan and common toy drones.
7. **Alarm rule**: in the default Never miss setting, two matches of the same pattern within two passes over the channels are enough. A Wi-Fi frame from a drone maker's MAC address or network name and a decoded DroneID or Remote ID also count. So does a Bluetooth advertisement from a maker's address, even if the drone is not flying. To stop alarms from your own devices, list their MAC addresses in `known_devices.txt` next to `app.py`, one per line. Their radio link and Remote ID still raise the alarm.

| Setting | Use it for |
|---|---|
| Never miss (DJI) | The default. Not measured on the full development set since v2.3.0; v2.0.0 had false alarms in 10 of 43 one-second indoor recordings and 4 of 90 Bluetooth ones |
| Balanced | Three matches and stronger evidence. Not measured on the full development set yet |
| Few false alarms | Four matches in two of three windows, like v1. Not measured on the full development set yet |

| Fingerprint | Spacing | Prefix | Seen on |
|---|---|---|---|
| DJI OcuSync | 15 kHz | 0.0703 | Air 2S, Mini 2, Mavic Pro, Mavic 2 Pro video |
| DJI OcuSync 4 | 30 kHz | 0.0703 | Mini 4 Pro |
| DJI OcuSync 2 control | one 69.27 us symbol repeated after 346.35 us | | Mavic 2 Pro |
| DJI Lightbridge | 10.9375 kHz | 1/8 | Inspire 2 |
| 5 MHz Wi-Fi | 78.125 kHz | 1/4 | Mavic Mini |
| 10 MHz Wi-Fi | 156.25 kHz | 1/4 | not seen in a recording yet |

There is no trained AI model, so the result can't depend on which dataset a clip came from.

## Decoders

| Decoder | Covers | Does not cover |
|---|---|---|
| DJI DroneID | OcuSync drones | Lightbridge drones (Inspire 2, Phantom 4), Mavic Mini, encrypted payloads of newer O4 drones |
| Wi-Fi MAC | 802.11a/g and 1-2 Mb/s 802.11b, also 5/10 MHz channels | 802.11n/ac/ax data, 5.5/11 Mb/s |
| Remote ID | Wi-Fi beacon, Wi-Fi NAN, Bluetooth 4 | Bluetooth 5 Long Range |

DJI sends DroneID about every 600 ms on changing 2.4 and 5.8 GHz channels, so many 2 s recordings hold none in view. Every decoded frame passed its checksum. Drone-maker MAC prefixes and network names are in `dronedet/drone_vendors.json`.

## Speed

The heavy work is in `native/dronecore.cpp`. Ready-built files for Windows and Linux x64 are included; on a Raspberry Pi run `sh native/build.sh`. The Parameters panel says whether the core loaded.

Work is spread over CPU cores (set on the left). To go faster, turn off `scan` (misses more), `deep_scan`, `droneid_search` or `dec_wifi`, or lower `dec_max_per_block`.

## Limits

- LTE leaking in from 2.3-2.4 GHz uses the same 15 kHz spacing as OcuSync and could match. Wi-Fi 6 can use 78.125 kHz spacing, though normally 20 MHz wide. Test both with your own recordings.
- A drone whose link is on 5.8 GHz can only be caught at 2.4 GHz when it sends DroneID there.
- Zero false alarms in a short test does not mean zero forever. The Accuracy tab shows the highest rate the data still allows.
- DroneID serials and pilot positions are personal data. Monitor only drones you have permission to.

- DJI O4 has only been measured on a Mini 4 Pro. Air 3, Mavic 3 Pro and later O4 drones have not been tested.
- 30 kHz spacing is also used by 4G/5G in some bands. The nearest 5G band starts at 2496 MHz, above what the app tunes to, but test near a mast.
- Frequency sweeps (LoRa-like), random FSK and Wi-Fi 6 in generated signals can be taken for OcuSync, Lightbridge or 5 MHz DJI Wi-Fi bursts. This was already so before v2.4.0.
- DJI Naza is a flight controller, not a radio. What can be detected is the remote it is flown with: FlySky, Spektrum, FrSky, ExpressLRS and some Futaba radios are recognised, DJI DT7/DR16 is not.
- Futaba (T14SG, T16IZ, T18SZ), FlySky AFHDS 3 (EL18) and FrSky X20R are recognised by a header measured from RFUAV recordings, with no checksum and no transmitter ID. EL18 and X20R come from one radio each, so another radio of the same type may be missed. FlySky AFHDS 2A and FrSky D16 also match RFUAV recordings; the other remote protocols have only been tested on simulated signals. The same remotes also fly model planes and drive cars, and mostly it is the pilot's remote that is heard, not the aircraft.
- Not recognised: Futaba T10J, ExpressLRS FLRC modes (F500, F1000), 900 MHz links, Graupner HoTT, DJI DT7.

## Several drones at once

Each type is detected separately, so different models show up as separate entries. Two drones of the same model share one entry unless a DroneID, MAC address or transmitter ID tells them apart. A very strong nearby drone can hide a weak one.

## Credits

Hobby remote settings: DIY-Multiprotocol-TX-Module, Deviation, TinyHawkFlyskyRx, ExpressLRS (facts about the signals, no code copied).

FFT: pocketfft (BSD, in `native/`).

DroneID format: Schiller et al., NDSS 2023, and proto17/dji_droneid (MIT). Remote ID format: opendroneid-core-c (Apache-2.0). Code here is an independent implementation.
