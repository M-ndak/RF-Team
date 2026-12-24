# Drone detector test bench

Detects drones, above all DJI, at 2.4 GHz, live from an ADALM-Pluto SDR or from raw IQ recordings. See [CHANGELOG](../CHANGELOG.md) for versions.

Contents: [Run](#run) · [Live from a Pluto](#live-from-a-pluto) · [Datasets](#datasets) · [How it works](#how-it-works) · [Speed](#speed) · [Limits](#limits)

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

Live reception has run on a physical Pluto since 2026-12-24. How often it misses a drone or gives a false alarm live has not been measured.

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

## How it works

The detector listens to 2.4 GHz and looks for patterns that drones and their remotes make. It works on signal timing, so it can detect an encrypted link without reading it. There is no trained AI model: every alarm traces back to a rule, and the result can't depend on which dataset a clip came from.

Numbers here are the defaults (Never miss) unless stated. Most can be changed in the Parameters panel; `dronedet/params.py` explains each one.

### Pipeline

```mermaid
flowchart TD
    A["Antenna and Pluto<br/>20 million samples/s"] --> C["Blocks of IQ samples<br/>live: 50 ms per channel<br/>files: 100 ms"]
    B["Recorded file"] --> C
    C --> D["Spectrogram and noise floor"]
    D --> E["Burst finder"]
    C --> F["Channel scan"]
    C --> G["Weak-signal scan"]
    C --> H["DroneID search"]
    C --> N["Narrow-signal finder"]
    E --> I["Symbol timing match<br/>OcuSync, O4, Lightbridge, narrow Wi-Fi"]
    E --> J["Hobby remote decoders"]
    N --> J
    E --> K["Wi-Fi and Bluetooth decoders<br/>MAC address, name, Remote ID"]
    I -->|DroneID-sized burst| L["DroneID decoder<br/>serial, positions"]
    H --> L
    F --> X["Wi-Fi 6 rejection"]
    I --> X
    X --> M["Tracker<br/>groups matches, adds evidence"]
    G --> M
    J --> M
    K --> M
    L --> M
    M --> O["Alarm rule"]
    O --> P["Web page"]
    O --> Q["results/live_log.csv"]
    O --> R["Captures folder<br/>if saving is on"]
```

| Step | Code |
|---|---|
| Receiving, gain, channel plan | `dronedet/live.py` |
| Reading recordings | `dronedet/iqio.py` |
| Order of the steps, several CPU cores | `dronedet/engine.py` |
| Burst finder, timing match, scans | `native/dronecore.cpp`, with a slower Python version of most of it in `dronedet/detector.py` |
| Naming bursts, tracker, alarm rule | `dronedet/detector.py` |
| Decoders | `dronedet/droneid.py`, `wifi.py`, `ble.py`, `remoteid.py`, `rc.py` |
| Wi-Fi 6 rejection | `dronedet/wifi6.py` |
| Web app and logs | `app.py`, `web/index.html` |

### 1. Receiving

**IQ samples.** The Pluto shifts a slice of the band down to zero frequency and measures it 20 million times a second. Each sample is a pair of numbers, I and Q. Together they give the wave's strength and its phase (angle).

**Channel plan.** The band is about 80 MHz wide, but one tuning hears only 18 MHz of it (9 MHz either side of the centre). The app hops over six centres: 2413.2, 2429.5, 2437.0, 2444.5, 2460.8 and 2474.5 MHz. Each stop is one 50 ms snapshot without gaps, after 1 ms is thrown away while the tuner settles. A pass takes at least 0.3 s, and longer in practice because USB 2.0 can't keep up.

**Automatic gain.** Gain is the receiver's volume. Too high and strong signals clip, too low and weak ones vanish. The app sets it itself, because the Pluto's own loop turns the gain up between bursts and clips the next one:

- Every channel starts at 40 dB and remembers its own gain, between 0 and 64 dB.
- Samples run from 0 to 2047. The strongest ones should land between 500 and 1800.
- Outside that range the gain moves towards a peak of 1200, up by at most 3 dB at a time.
- If more than 0.02 % of samples clip, the gain drops 12 dB and the snapshot is taken again, up to four attempts in all.

**Recordings** are read in 100 ms blocks. Each block repeats the last 1.2 ms of the one before, so a burst cut by the edge is seen whole.

### 2. Finding signals

Four searches run on every block, plus one for narrow remotes.

**Burst finder.** A spectrogram shows energy over time and frequency, in cells of about 17 us by 58.6 kHz.

1. The noise level of each frequency is taken from its quietest 8 % of moments.
2. Cells at least 6 dB above that noise are kept, unless they are 22 dB weaker than the strongest signal at the same instant (splatter).
3. Neighbouring cells are joined into bursts. Bursts shorter than 120 us or narrower than 0.5 MHz are dropped.
4. Each burst gets a start, length, frequency, width and strength.

**Channel scan.** The timing match of step 3 is slid along every channel, whether or not a burst stands out. This is the main protection against misses. It needs the C++ core.

| Pattern | Slice searched | Channel spacing | Symbols averaged |
|---|---|---|---|
| OcuSync control | 1.6 MHz | 1 MHz | 6 |
| OcuSync video | 5.6 MHz | 5 MHz | 12 |
| Lightbridge control | 1.36 MHz | 1 MHz | 8 |
| Lightbridge video | 5.0 MHz | 5 MHz | 10 |
| 5 MHz Wi-Fi | 4.4 MHz | 2.5 MHz | 8 |
| OcuSync 2 control | 1.6 MHz | 1 MHz | 1 |

OcuSync 4 and 10 MHz Wi-Fi are not in this scan, so they are only found when a burst stands out from the noise.

**Weak-signal scan.** For steady OcuSync video below the noise. OcuSync fits exactly 7 symbols into 0.5 ms, so 20 ms of signal can be folded on top of itself 40 times. Noise averages out and the pattern stays. The peak must be 6.5 times the background and clearly beat two wrong timings.

**DroneID search.** Looks for DJI's DroneID sync signals on their known channels: 2399.5 MHz and every 15 MHz up to 2474.5 MHz. The live channel plan covers all of these except 2399.5 MHz. See [DroneID](#dji-droneid).

**Narrow-signal finder.** Finds signals up to 0.75 MHz wide and 2.5 to 9 ms long, for FrSky remotes that are too narrow for the burst finder.

### 3. Symbol timing match

DJI links use OFDM: data goes out in short symbols, on many carriers at once. Each symbol starts with a copy of its own ending, called the cyclic prefix. So the signal matches a delayed copy of itself, but only if the delay equals the symbol length:

```
     prefix             symbol
   [ C C C ][ A A A A B B B B C C C ]
       |_________ delay _________|        the two C parts are equal
```

The app multiplies the signal by its delayed copy, adds up the products over one prefix, and folds the result over all symbols:

```
match = | sum of y[n + L] * conj(y[n]) |  /  sum of the power        0 = nothing alike, 1 = identical
```

`L` is the delay in samples. Noise lowers the match: it is roughly signal / (signal + noise).

| Fingerprint | Spacing | Delay that matches | Prefix | Seen on |
|---|---|---|---|---|
| DJI OcuSync | 15 kHz | 66.7 us | 0.0703 (4.7 us) | Air 2S, Mini 2, Mini 3, Mavic Pro, Mavic 2 Pro video |
| DJI OcuSync 4 | 30 kHz | 33.3 us | 0.0703 (2.3 us) | Mini 4 Pro |
| DJI OcuSync 2 control | one 69.27 us symbol, repeated | 346.35 us | | Mavic 2 Pro |
| DJI Lightbridge | 10.9375 kHz | 91.4 us | 1/8 (11.4 us) | Inspire 2 |
| 5 MHz Wi-Fi | 78.125 kHz | 12.8 us | 1/4 (3.2 us) | Mavic Mini |
| 10 MHz Wi-Fi | 156.25 kHz | 6.4 us | 1/4 (1.6 us) | not confirmed in a recording yet |

Ordinary 20 MHz Wi-Fi repeats after 3.2 us and matches none of these.

**Evidence.** A match is turned into a score: roughly how many zeros the odds against pure noise have.

```
evidence = -(N - 1) * log10(1 - match^2) - log10(positions tried)
```

`N` is the number of independent samples behind the match, so long, wide bursts give more. Example: a 1.4 MHz wide burst of 7 OcuSync symbols has N = 41, and a match of 0.7 scores about 10. The odds are against random noise only. Other signals can beat them, which is why there are more checks.

**A burst counts only if all of these hold:**

- it lasts at least 3 symbols
- the match is at least 0.4
- it beats four wrong delays (0.83, 0.91, 1.09 and 1.17 times the right one) by 0.12, and they reach at most 65 % of it. A match over 0.9 may instead win by 0.2
- its evidence is at least 5, or 4 in the channel scan, which uses a similar set of checks

**Checks against look-alikes:**

| Look-alike | Check |
|---|---|
| Frequency sweeps taken for OcuSync 4 | A real prefix matches at one spot in each symbol, a sweep almost everywhere. The typical match must be under half of the best one |
| Ordinary Wi-Fi taken for 10 MHz Wi-Fi | Dropped if it repeats better after 3.2 us than after 6.4 us |
| Wi-Fi 6 taken for 5 or 10 MHz Wi-Fi | Same timing, so the carriers are checked: DJI leaves the middle one and both edges empty |
| Slices of wide Wi-Fi taken for OcuSync 2 control | Dropped if they overlap a wide Wi-Fi burst |

### 4. Decoding identities

Detection says "this looks like DJI". Decoding reads an actual message. Except for hobby remotes, every decoded frame has passed a checksum, so damaged ones are thrown away.

| Decoder | Covers | Does not cover |
|---|---|---|
| DJI DroneID | OcuSync drones | Lightbridge drones (Inspire 2, Phantom 4), Mavic Mini, encrypted payloads of newer O4 drones |
| Wi-Fi MAC | 802.11a/g and 1-2 Mb/s 802.11b, also 5/10 MHz channels | 802.11n/ac/ax data, 5.5/11 Mb/s |
| Bluetooth | Bluetooth LE advertisements | Everything else |
| Remote ID | Wi-Fi beacon, Wi-Fi NAN, Bluetooth 4 | Bluetooth 5 Long Range |

Addresses and broadcasts can be faked, and a drone maker's address proves only that such a device is near, not that it is flying.

#### DJI DroneID

A burst DJI drones broadcast about every 600 ms, on changing 2.4 and 5.8 GHz channels. Many 2 s recordings hold none in view.

**Layout.** At 15.36 million samples/s, a symbol is 1024 samples (66.67 us) plus a prefix of 72 samples, or 80 for the first and last. Nine symbols make 9880 samples, or 643 us. Each uses 600 carriers 15 kHz apart, about 9 MHz.

| Symbol | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|---|---|---|---|
| Holds | not used | data | data | ZC root 600 | data | ZC root 147 | data | data | data |

**1. Find it.** Symbols 4 and 6 never change. They are Zadoff-Chu (ZC) sequences, 601 numbers from one formula:

```
z(n) = e^(-j * pi * u * n * (n + 1) / 601)        n = 0 ... 600,  u = 600 or 147 (the root)
```

All have the same strength and only the angle changes. The middle one is dropped, because the centre carrier is empty.

| n | 0 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| Root 600 | 0 | 0.6 | 1.8 | 3.6 | 6.0 degrees |
| Root 147 | 0 | -88.1 | 95.8 | -168.3 | -160.5 degrees |

Compared with itself, a sequence scores 1.0 when lined up and 0.0 when shifted by any step. The two roots score 0.04 against each other. Both must match at 0.2 or more, 142.7 us apart. In 2000 tries, pure noise scored 0.09 at most against one of them. Two are needed because a frequency error moves a single peak in time; the two roots move differently, which gives away the true time and frequency.

**2. Correct it.**

- Frequency: an error of 1 kHz turns the signal by 24 degrees over one symbol. The turn is measured between each prefix and the ending it was copied from. Errors of whole carriers are tried from -20 to +20 (300 kHz either way).
- Distortion: on each ZC carrier, distortion = received / known. The data carriers are turned back by that angle, and weak carriers count for less.

**3. Read the carriers.** Each points in one of four directions (QPSK), worth 2 bits:

| Angle | 45 | 135 | 225 | 315 degrees |
|---|---|---|---|---|
| Bits | 00 | 10 | 11 | 01 |

Every bit keeps a confidence, because an angle near a boundary could be either. 6 symbols x 600 carriers x 2 bits = 7200 bits.

**4. Unscramble.** The bits were flipped with a fixed list of 7200 bits, a Gold sequence. It comes from two 31-bit registers:

```
x1(n+31) = x1(n+3) xor x1(n)                              start: 1 followed by 30 zeros
x2(n+31) = x2(n+3) xor x2(n+2) xor x2(n+1) xor x2(n)      start: 0x12345678
list(n)  = x1(n+1600) xor x2(n+1600)                      begins 1101 0010 1110 0001
```

Flipping twice restores the original: 0110 xor 1101 = 1011, and 1011 xor 1101 = 0110. This is not encryption, because the start value is public.

**5. Repair errors.** The message is 1408 bits (176 bytes). The drone sends it with two sets of check bits: one made from the message in order, one from the message shuffled by `position = (43 i + 88 i^2) mod 1408`. With a few ending bits that is 4236 bits, repeated about 1.7 times to fill 7200. The repeats are added together. Then two decoders, one for each order, pass their confidence back and forth for up to 6 rounds (a turbo code). Noise that ruins neighbouring bits in one order is spread out in the other.

**6. Check it.** A 24-bit CRC covers all 176 bytes. Random data passes about once in 16.8 million. A second, 16-bit CRC covers the 89 bytes of telemetry. If only that one fails, the data is shown but marked.

**7. Read the fields.** Bytes are counted from 0:

| Bytes | Field | Conversion |
|---|---|---|
| 1 | Message type | 0x10 = telemetry |
| 3-4 | Sequence number | |
| 7-22 | Serial number | text |
| 23-30 | Drone longitude, latitude | / 174533 = degrees |
| 31-34 | Altitude, height | feet / 3.281 = metres |
| 35-40 | Speed north, east, up | as sent |
| 51-58 | Pilot latitude, longitude | / 174533 |
| 59-66 | Home longitude, latitude | / 174533 |
| 67 | Model | 63 = Mini 2, 66 = Air 2S, ... |
| 89-90 | 16-bit CRC | |

Angles are stored in radians x 10,000,000, and one degree is 0.0174533 radians. A raw latitude of 3232421 is 18.5204 degrees. One step is about 0.6 m.

#### Wi-Fi: MAC address and network name

Wi-Fi encrypts what a frame carries, but not the addresses on it, so no password is needed.

1. **Start.** Every frame opens with a training signal that is the same on all devices. The app searches for its two equal 64-sample halves.
2. **Correct.** The turn between the halves gives the frequency error. Received / known gives the distortion on each carrier.
3. **Header.** One symbol gives the speed (6 to 54 Mb/s) and the length.
4. **Bits.** Each symbol has 48 data carriers with 1, 2, 4 or 6 bits each. The bits are put back in order, repaired by a Viterbi decoder and unscrambled.
5. **Check.** The last 4 bytes are a CRC-32 of the rest.
6. **Read.** Counting from 0, bytes 4-9 are the receiver's address and, in most frames, 10-15 the sender's. Beacons and probe responses also hold the network name and channel.

DJI's 5 and 10 MHz Wi-Fi is the same signal played at a quarter or half speed, so the same decoder reads it. Old 1 and 2 Mb/s 802.11b frames have their own decoder, which looks for the 11-chip Barker code.

**From address to maker.** The first three bytes name the maker: `04:a8:5a` is DJI. Prefixes and network names such as `TELLO-` are in `dronedet/drone_vendors.json`. Drones with an unlisted prefix are not recognised this way.

#### Bluetooth

1. Advertisements use three channels: 2402, 2426 and 2480 MHz.
2. Small shifts up or down in frequency are the ones and zeros, 1 million a second.
3. Every advertisement holds the same 32-bit code, `0x8E89BED6`. At most one bit may be wrong.
4. The rest is unscrambled with a sequence that depends on the channel, and checked with a 24-bit CRC.
5. The 6-byte address follows, then the device name (such as `DJI-AIR3S-1A2B`) or Remote ID. Addresses marked random are never matched to a maker.

#### Remote ID

The public standard for drones to identify themselves (ASTM F3411). It arrives in one of three ways:

| Carried by | Recognised by |
|---|---|
| Wi-Fi beacon | Vendor element FA-0B-BC, type 0D |
| Wi-Fi NAN | Service ID 88-69-19-9D-92-09 |
| Bluetooth 4 | Service data FFFA, code 0D |

Messages are 25 bytes each, alone or in a pack: serial number and aircraft type, position with speed and height, description, pilot position, and operator ID. Positions are degrees x 10,000,000. Heights are in steps of 0.5 m, starting from -1000 m. An older DJI beacon element (26-37-12) is read for its serial number only.

#### Hobby remotes

Most send bits by shifting frequency. The app recovers the bits and looks for a pattern fixed for that protocol, then for a checksum where one is known.

| Remote | Bits per second | Looked for | Checksum |
|---|---|---|---|
| FlySky AFHDS, AFHDS 2A | 500 k | ID `5475c52a`, the same on every radio | CRC-16, if enough of the packet was heard |
| FlySky AFHDS 3 (EL18) | 1.3 M | 56-bit header, measured | none known |
| FrSky D8 | 31 k | `d391` | CRC-16, required |
| FrSky D16 | 70 k or 77 k | `d391d391` | CRC-16, marked if it fails |
| FrSky X20R | 125 k | 56-bit header, measured | none known |
| Futaba T14SG, T16IZ, T18SZ | 1.5 M | 96-chip header, measured | none known |
| Spektrum DSM2, DSMX | 1 M chips | 64-chip start codes, at most 6 wrong | not used |
| Hubsan | 100 k | `201041` header | byte sum, required |
| Toy drones (XN297, V2x2, Syma) | 250 k or 1 M | Chip or model header | required |

ExpressLRS uses LoRa: frequency sweeps, 812.5 kHz wide. Multiplying by the opposite sweep turns each into a steady tone. The app needs at least 6 equal sweeps, followed by sweeps in the other direction. It is called ExpressLRS if it sits on that system's 1 MHz channel grid, otherwise "LoRa remote".

"Measured" headers come from recordings, not from published protocols. See [Limits](#limits).

### 5. Tracker and alarm rule

The tracker groups matches of the same kind, so OcuSync video and a FlySky remote are counted separately. Live, it decides after every snapshot; in files, every 200 ms.

**Radio links.** An alarm needs 2 matches of the same pattern and a total evidence of 5:

- Matches are collected over the last two passes of the channel plan (12 snapshots), or 3 windows in a file. The pattern must also be present now.
- One burst adds at most 12, so a single odd burst can't raise the alarm.
- These count as enough alone: a remote's packet with a correct checksum, and one weak-signal hit, which already averages 20 ms.

**Identities** skip the evidence score, so these alarms can show a score of 0:

- A decoded DroneID or Remote ID raises the alarm at once and holds it for 2 s.
- One Wi-Fi or Bluetooth frame from a drone maker's address is enough, and so is a drone's network name. A Bluetooth one counts even if the drone is not flying: some DJI drones keep advertising after being switched off.
- To stop alarms from your own devices, list their MAC addresses in `known_devices.txt` next to `app.py`, one per line. Their radio link and Remote ID still raise the alarm.

**Hold.** The alarm stays on for two more passes after the last sign, or 5 windows in a file, so it doesn't flicker. Balanced holds for 2 windows in a file, and Few false alarms doesn't hold at all.

| Setting | Matches | Evidence | Maker frames | Notes |
|---|---|---|---|---|
| Never miss (DJI) | 2 | 5 | 1 | The default. Not measured on the full development set since v2.3.0; v2.0.0 had false alarms in 10 of 43 one-second indoor recordings and 4 of 90 Bluetooth ones |
| Balanced | 3 | 15 | 3 | Bursts must also be stronger: 8 dB and a match of 0.5. Not measured on the full development set yet |
| Few false alarms | 4 | 25 | 8 | Two of three windows must agree, like v1. Not measured on the full development set yet |

### 6. Output

- **Web page**: spectrogram, alarm, the reason for each candidate, and decoded identities.
- **`results/live_log.csv`**: one row each time a live alarm starts or clears, with time, evidence and what was heard. `what` is written when the alarm starts, so drones that appear later in the same alarm are missing.
- **`Captures`**: the raw signal behind an alarm, if saving is on. Up to 100 files per session, 4 MB each.
- **Accuracy test**: one CSV and one JSON file for each run, in `results`.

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
