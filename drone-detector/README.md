# Drone detector test bench

Plays raw IQ recordings through a 2.4 GHz drone detector. No SDR needed.

## Run

Double-click `run_app.bat` (needs Python 3.10+). A page opens at http://127.0.0.1:8737. Nothing leaves the computer.

1. Pick a recording, press **Play**.
2. Open **Accuracy**, press **Measure accuracy** to score many files at once. Results are saved in `results/`.
3. Change parameters on the right and repeat.

Other commands: `python tests/selftest.py` checks everything. `python find_fingerprint.py "file.dat"` learns the signal structure of a drone the detector misses.

## Datasets

| Set | Counts as | Notes |
|---|---|---|
| DroneDetect | drone | Read straight from the `.zip`. Don't unpack it: 66 GB becomes about 375 GB. A `.zip` still downloading works too, for the files already complete. |
| NIST Wi-Fi/Bluetooth | no drone | Needs the finished `.h5` files |
| Anything else | by name | Put `drone`/`dji` or `nodrone`/`background` in the name, and the rate and centre like `_20MSps_2437MHz`. Types: .cf32 .dat .cs16 .iq .bin .cs8 .cu8 .sigmf-data |

## How it decides

1. **Burst finder**: spectrogram, noise floor per frequency, energy above it.
2. **Fingerprint**: DJI links use OFDM with 15 kHz subcarriers, so each 66.7 us symbol starts with a copy of its own end. The detector folds each burst at that period and measures the match, then repeats at wrong periods. A burst counts only if the right period clearly wins and chance is below 1 in 100,000.
3. **Weak-signal scan**: the same test averaged over 20 ms, for steady video links below the noise.
4. **Alarm rule**: enough evidence and enough bursts in a 200 ms window, in M of the last N windows. A decoded DroneID or Remote ID alarms at once.

There is no trained AI model, so the result can't depend on which dataset a clip came from.

## Decoders

| Decoder | Covers | Does not cover |
|---|---|---|
| DJI DroneID | OcuSync 2/3 | Encrypted payloads of newer (O4) drones |
| Wi-Fi MAC | 802.11a/g and 1-2 Mb/s 802.11b, also 5/10 MHz channels | 802.11n/ac/ax data, 5.5/11 Mb/s |
| Remote ID | Wi-Fi beacon, Wi-Fi NAN, Bluetooth 4 | Bluetooth 5 Long Range |

Every decoded frame passed its checksum. Drone-maker MAC prefixes and network names are in `dronedet/drone_vendors.json`.

## Limits

- Other 15 kHz OFDM systems, such as LTE leaking in from 2.3-2.4 GHz, would match. Test this with your own recordings.
- Drones with ordinary Wi-Fi links show up through their MAC or network name only. Turn on `mac_alarms` to alarm on them.
- Zero false alarms in a short test does not mean zero forever. The Accuracy page shows the highest rate the data still allows.
- DroneID serials and pilot positions are personal data. Monitor only drones you have permission to.

## Credits

DroneID format: Schiller et al., NDSS 2023, and proto17/dji_droneid (MIT). Remote ID format: opendroneid-core-c (Apache-2.0). Code here is an independent implementation.
