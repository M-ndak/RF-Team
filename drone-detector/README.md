# Drone detector test bench

Plays raw IQ recordings through a 2.4 GHz drone detector. No SDR needed. See [CHANGELOG](../CHANGELOG.md) for versions.

## Run

Double-click `run_app.bat` (needs Python 3.10+). A page opens at http://127.0.0.1:8737. Nothing leaves the computer.

| Tab | What it does |
|---|---|
| Playback | Spectrum, alarm, live accuracy, candidates with reasons, decoded identities |
| Accuracy | Scores many recordings, updating with every 200 ms window. Alarm rule sliders re-score at once |
| Features | 19 measurements for each signal, and a CSV of every burst |

Other commands: `python tests/selftest.py` checks everything. `python find_fingerprint.py "file.dat"` learns the symbol pattern of a drone the detector misses; put the result in `custom_scs_khz` and `custom_cp_ratio`.

## Reserved test data

Choose **Reserved** on the Accuracy tab for an honest score. The rule is in `iqio.splits`.

| Set | Development (seen) | Reserved (never opened) |
|---|---|---|
| DroneDetect | Bluetooth folder: all Air 2S and Disco; takes 00 and 01 of Inspire 2, Mavic Mini, Mavic Pro, Mavic 2 | Everything else: takes 02-04 of those four, all Phantom 4, and the whole CLEAN, WIFI and BOTH folders |
| NIST | First 90 captures of each file | Last 90 of each file |

If you tune parameters on the reserved set, it stops being a fair test.

## Datasets

| Set | Counts as | Notes |
|---|---|---|
| DroneDetect | drone | Read straight from the `.zip`. Don't unpack it: 66 GB becomes about 375 GB. A `.zip` still downloading works too, for the files already complete |
| NIST Wi-Fi/Bluetooth | no drone | `.h5` files |
| Anything else | by name | Put `drone`/`dji` or `nodrone`/`background` in the name, and the rate and centre like `_20MSps_2437MHz`. Types: .cf32 .dat .cs16 .iq .bin .cs8 .cu8 .sigmf-data |

## How it decides

1. **Burst finder**: spectrogram, noise floor per frequency, energy above it.
2. **Fingerprint**: OFDM symbols start with a copy of their own end. The detector folds each burst at a known drone symbol length and measures the match, then repeats at wrong lengths. A burst counts only if the right one clearly wins and chance is below 1 in 100,000.
3. **Weak-signal scan**: the same test averaged over 20 ms, for steady OcuSync video below the noise.
4. **DroneID search**: a matched filter on DJI's known DroneID channels.
5. **Alarm rule**: enough evidence and bursts in a 200 ms window, in M of the last N windows; or sustained traffic from a drone maker's MAC address; or a decoded DroneID or Remote ID, held for 2 s.

| Fingerprint | Spacing | Prefix | Seen on |
|---|---|---|---|
| DJI OcuSync | 15 kHz | 0.0703 | Air 2S, Mini 2, Mavic Pro, Mavic 2 Pro |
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

Work is spread over CPU cores (set on the left). To go faster, turn off `deep_scan`, `droneid_search` or `dec_wifi`, or lower `dec_max_per_block`.

## Limits

- LTE leaking in from 2.3-2.4 GHz uses the same 15 kHz spacing as OcuSync and could match. Wi-Fi 6 can use 78.125 kHz spacing, though normally 20 MHz wide. Test both with your own recordings.
- A drone whose link is on 5.8 GHz can only be caught at 2.4 GHz when it sends DroneID there.
- Zero false alarms in a short test does not mean zero forever. The Accuracy tab shows the highest rate the data still allows.
- DroneID serials and pilot positions are personal data. Monitor only drones you have permission to.

## Credits

DroneID format: Schiller et al., NDSS 2023, and proto17/dji_droneid (MIT). Remote ID format: opendroneid-core-c (Apache-2.0). Code here is an independent implementation.
