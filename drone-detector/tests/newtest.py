"""Checks added in v3: DroneID telemetry, new remotes and links, Wi-Fi coverage, staying on a channel, the computer's own radios.
Everything here is generated. selftest.py runs it; python tests/newtest.py runs it alone."""
import ctypes
import os
import sys
import types
R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [R, os.path.join(R, "tests")]
import numpy as np
import rcsynth
import synth as S
from dronedet import ble, detector as D, droneid, engine, links, live, pcradio, rc, remoteid, wifi
from dronedet.dsp import extract
from dronedet.params import Params

FS = 20e6


def look(x, fc=2437e6, **over):
    """all signals the engine names in one snapshot"""
    x = x.astype(np.complex64)
    p = Params(over)
    fl = D.noise_floor(x, FS, p, 9.5e6, None)
    k, w, _ = engine.detect_block(x, 0, True, FS, fc, 9.5e6, dict(p), fl, False, 2)
    return k + w


def run(check):
    # ---- DroneID
    a = dict(lat=18.5204, lon=73.8567, alt=612., height=40., vn=5., ve=-5., vu=1.5, heading=250.)
    x = S.place(S.noise(int(.05 * FS), .15, 3), S.droneid_burst(S.droneid_payload(**a)), 15.36e6, FS, .02, 2.5e6, 1.)
    d = next((f for b in look(x, 2427e6) for f in b["frames"] if f.get("type") == "DJI DroneID"), {})
    check("DroneID: every flight value comes back as sent", bool(d) and abs(d["lat"] - 18.5204) < 6e-6 and abs(d["lon"] - 73.8567) < 6e-6 and abs(d["altitude_m"] - 612) < .4 and abs(d["height_m"] - 40) < .4
          and d["heading"] == 250. and d["course"] == 315. and abs(d["speed_ms"] - 7.07) < .01 and d["v_up"] == 1.5 and abs(d["pilot_lat"] - 18.5194) < 6e-6 and abs(d["home_lat"] - 18.5184) < 6e-6 and d["gps_time"].endswith("UTC"))
    q = bytearray(176)
    q[:10] = bytes([88, 0x10]) + b"INFP" + b"\1\2\3\4"
    e = droneid.parse(bytes(q))
    check("DroneID: an encrypted O4 packet is labelled, without a made-up serial number or position", e.get("encrypted") and e["session"] == "01020304" and "serial" not in e and "lat" not in e)
    q = bytearray(S.droneid_payload(**a).ljust(176, b"\0"))
    q[20] ^= 0x55
    e = droneid.parse(bytes(q))
    check("DroneID: a packet that fails its inner checksum shows no position", "lat" not in e and "serial" not in e)
    m = bytearray(25)
    m[0], m[1], m[2], m[3], m[4] = 0x12, 0x22, 40, 60, 4
    m[5:13] = int(18.52e7).to_bytes(4, "little") + int(73.85e7).to_bytes(4, "little")
    r = remoteid.message(bytes(m))
    check("Remote ID: position, direction, speed and climb rate", abs(r["lat"] - 18.52) < 1e-6 and r["course"] == 220 and r["speed_ms"] == 15. and r["v_up"] == 2. and r["state"] == "in the air")
    fr = bytes([1, 1, 1, 4, 4]) + int(18.52e5).to_bytes(4, "big") + bytes([5, 4]) + int(73.85e5).to_bytes(4, "big") + bytes([10, 1, 7, 11, 2, 0, 90])
    r = remoteid.from_ie(remoteid.FR_OUI + b"\1" + fr) or {}
    check("Remote ID: the French beacon", abs(r.get("lat", 0) - 18.52) < 1e-5 and r.get("speed_ms") == 7 and r.get("heading") == 90)

    # numbers read from two DroneDetect flights at about 20 m, as the drone sent them: altitude 20 and 23, height 190 and 202
    e = droneid.parse(bytes(S.droneid_payload(**{**a, "alt": 23, "height": 20.2}).ljust(176, b"\0")))
    check("DroneID: altitude is in whole metres, height in tenths", (e.get("altitude_m"), e.get("height_m")) == (23., 20.2))

    # ---- false matches of the OcuSync 2 control link
    from dronedet import oc2
    r = np.random.default_rng(8)
    real = S.mavic2_burst(r)
    fake = real.copy()
    fake[133:266] = fake[798:931] = S.mavic2_burst(r)[:133]              # right timing, wrong content
    f = lambda q: [b for k in range(3) for b in look(S.place(S.noise(1000000, .4, k), q, 1.92e6, FS, .02, 3.5e6)) if b.get("fp") == "ocusync2"]
    good, bad = f(real), f(fake)
    check(f"OcuSync 2 control: the real link is found ({len(good)} of 3), a copy with the right timing but no sync sequence is not", len(good) == 3 and not bad)
    check("OcuSync 2 control: found with a frequency error of 60 kHz", oc2.sync(S.place(S.noise(200000, 2., 1), real, 1.92e6, FS, .003, 3.56e6), FS, .003, 3e6)[0] > .7)
    from dronedet.detector import Tracker
    t = Tracker(Params())
    lone = {"t": .05, "dur": 8e-4, "f": 0., "bw": 1.4e6, "us": 800., "snr": 15., "rho": .97, "ctrl": .6, "ev": 9.1, "kind": "drone_control", "fp": "lightbridge", "frames": []}
    t.add(lone, 0., 2.43e9)
    w = t.close_window(0., .2, [lone], [])
    check("One lone match is listed as possible, not as a drone", not w["alarm"] and t.candidates()[0]["verdict"] == "possible")

    # ---- links that are hard to see
    rng = np.random.default_rng(4)
    sent = lambda l, n: any((b.get("rc") or "").startswith(n) for b in l)
    check("ExpressLRS F500 and F1000", sum(sent(look(S.flrc_stream(.05, rng) + S.noise(1000000, .4, k)), "ExpressLRS F500") for k in range(4)) == 4)
    n = 0
    for k in range(6):
        b, _, bw = rcsynth.ALL["ExpressLRS"]
        x = S.noise(1000000, 1., k).astype(np.complex64)
        for t in (.005, .02, .035):
            s = b(rng)
            f = 2400.4e6 + 1e6 * int(rng.integers(30, 44)) - 2437e6
            i = int(t * FS)
            x[i:i + len(s)] += np.sqrt(2 * bw / FS) * s * np.exp(2j * np.pi * f / FS * np.arange(len(s)))
        n += bool(links.lora_scan(x, FS, 2437e6, 9.5e6))
    check(f"ExpressLRS at the level of the noise ({n} of 6 snapshots)", n >= 5)
    check("ExpressLRS search finds nothing in plain noise", not any(links.lora_scan(S.noise(1000000, 1., 50 + k).astype(np.complex64), FS, 2437e6, 9.5e6) for k in range(10)))
    for name, T in links.LINES.items():
        l = look(S.analog(.05, rng, line=T) * np.exp(2j * np.pi * 2e6 / FS * np.arange(1000000)) + S.noise(1000000, .3, 1))
        check(f"Analog video, {name}, and it is not mistaken for DJI", sent(l, f"Analog video ({name})") and not any(b.get("fp") for b in l))
    for s8 in (True, False):
        ad = bytes([30, 0x16, 0xFA, 0xFF, 0x0D, 1]) + S.rid_pack()[1][0]
        l = look(S.place(S.noise(1000000, .3, 5), S.ble_coded(ad, s8=s8), 8e6, FS, .01, 2420e6 - 2424e6), 2424e6)
        check(f"Bluetooth Long Range Remote ID at {125 if s8 else 500} kb/s", any(f.get("remote_id", {}).get("serial", "").startswith("TEST") for b in l for f in b["frames"]))
    got = {rc.cc2500(np.r_[np.zeros(4000), rcsynth.tfhss_air(rng, n=n), np.zeros(4000)], FS, 0., 1450, 2407.5e6 + 2e6 * (n - 1))["note"] for n in (2, 9, 30)}
    check("Futaba T-FHSS Air: one radio gives the same code on every channel", len(got) == 1)

    # ---- v3.1: more remotes, and phone masts
    from dronedet import mobile, zigbee
    put = lambda q, f, a=3., k=1: S.place(S.noise(1000000, .3, k), q, FS, FS, .01, f, a)
    frame = b"\x41\x88\x07" + rng.bytes(30)
    on, off = look(put(rcsynth.oqpsk(frame), 2440e6 - 2437e6)), look(put(rcsynth.oqpsk(frame), 2439e6 - 2437e6))
    check("802.15.4: ordinary Zigbee is left alone, the same frame off Zigbee's channels is a remote", not any(b["kind"].startswith("drone") for b in on) and sent(off, "802.15.4 remote"))
    r = zigbee.decode(rcsynth.oqpsk(frame) * np.exp(2j * np.pi * 70e3 / FS * np.arange(len(rcsynth.oqpsk(frame)))), FS, 0.)
    check("802.15.4: the frame comes back as sent, with a 70 kHz frequency error", r and r["crc_ok"] and r["payload"][:-2] == frame)
    def nets(fcs):
        t = Tracker(Params())
        for i, f in enumerate(fcs):
            for b in look(put(rcsynth.oqpsk(frame), f - 2437e6)):
                t.add(b, .05 * i, 2437e6)
        return [c["label"] for c in t.candidates() if c["strong"]]
    a, b = nets([2440e6] * 3), nets([2440e6, 2430e6, 2435e6])
    check("802.15.4: a home network on one channel stays quiet, the same network hopping over channels is a remote", not a and any("hopping remote" in q for q in b))
    l = [b for b in look(put(rcsynth.flrc(rng), 2.4e6)) if b.get("rc") == "FLRC remote"]
    check("FLRC: the transmitter's own 32-bit code is read", len(l) >= 1 and l[0]["frames"][0]["id"] == "97fe5366")
    check("A very strong, close FrSky remote is not thrown out as too wide", sent(look(put(rcsynth.d8(rng), 2.4e6, 300.)), "FrSky D8"))
    half = np.unpackbits(np.frombuffer(bytes.fromhex("66cd7c50"), np.uint8), bitorder="little")
    q = rcsynth.gfsk(np.r_[np.tile([1, 1, 0, 0], 16), half, [0, 1, 0, 1], half, rng.integers(0, 2, 64 * 9)], 1e6, 270e3, FS)
    check("Walkera DEVO: a start code as a real DEVO sends it", sent(look(put(q, 2.4e6)), "Walkera DEVO"))
    # a 5G mast: four 30 kHz OFDM symbols, the first holding the published sync sequence
    def ofdm(first=None, syms=8, nc=240):
        o = []
        for j in range(syms):
            F = np.zeros(512, complex)
            k = np.arange(nc) - nc // 2
            F[k % 512] = np.exp(.5j * np.pi * rng.integers(0, 4, nc))
            if j == 0 and first is not None:
                F[:] = 0
                F[(np.arange(127) - 63) % 512] = first
            t = np.fft.ifft(F) * 512 / np.sqrt(nc)
            o.append(np.r_[t[-36:], t])
        return np.concatenate(o)
    seq = np.round(np.fft.fft(mobile.PSS[1]).real / np.abs(np.fft.fft(mobile.PSS[1])).max())[(np.arange(127) - 63) % 256]
    mast, drone = ofdm(seq, 4), ofdm(None, 4)
    f = lambda q: mobile.synced(S.place(S.noise(200000, .3, 2), q, 15.36e6, FS, .004, 3e6, 2.), FS, .004, len(q) / 15.36e6, 3.3e6)
    a, b = f(mast), f(drone)
    check(f"5G mast: its sync sequence is recognised ({a:.2f}), a drone-like signal has none ({b:.2f})", a > .4 and b < .2)
    y = S.place(S.noise(200000, .02, 2), ofdm(None, 8), 15.36e6, FS, .004, 0., 1.)
    e = np.abs(y) ** 2
    e = (e - e[80000:85000].mean()).astype(complex)
    d = 8 * 548 / 15.36e6
    check("Receiver overload: the squared copy of a strong signal is recognised, the signal itself is not", mobile.overload(e, FS, .004, d) > .9 and mobile.overload(y, FS, .004, d) < .3)

    # ---- the channel plan
    F, cover = 100e6, {"OFDM": set(), "DSSS": set()}
    for name, sig, rate in (("OFDM", S.ofdm6(S.beacon()), 20e6), ("DSSS", S.dsss1(S.beacon()), 22e6)):
        for ch in range(1, 14):
            f = 2407e6 + 5e6 * ch
            for fc in live.SCAN:
                if abs(f - fc) < 9e6 and ch not in cover[name]:
                    y = extract(S.place(S.noise(int(.012 * F), 1e-6), sig, rate, F, .003, f - fc), F, 0., 19.6e6, FS)
                    if any(q.get("remote_id") for b in look(y + S.noise(len(y), .1), fc) for q in b["frames"]):
                        cover[name].add(ch)
    check(f"Scan: Wi-Fi Remote ID is read on all 13 channels ({len(cover['OFDM'])} and {len(cover['DSSS'])})", all(len(v) == 13 for v in cover.values()))
    half = live.LiveSource(live.SCAN, FS, .05).half
    seen = lambda f, w: any(abs(f - c) + w <= half for c in live.SCAN)
    check("Scan: all three Bluetooth advertising channels and every DroneID channel are inside the view", all(seen(f, .6e6) for f in ble.ADV) and all(seen(f, 4.6e6) for f in droneid.CHANNELS if 2.41e9 < f < 2.48e9))
    check("Scan: there is no hole between 2401.2 and 2483.9 MHz", all(seen(f, 0) for f in np.arange(2401.2e6, 2483.9e6, 1e5)))
    u = live.LiveSource(live.SCAN, FS, .05)
    o = u.order()
    first = [next(o) for _ in range(6)]
    u.notice(live.SCAN[4])
    then = [next(o) for _ in range(36)]
    share = then.count(live.SCAN[4]) / 36
    after = [next(o) for _ in range(300)][-12:]
    check(f"Staying on a channel: it gets {share * 100:.0f}% of the snapshots, all others keep their turn, and it ends by itself", first == live.SCAN and share > .45 and all(then.count(c) >= 3 for c in live.SCAN) and after.count(live.SCAN[4]) == 2)

    # ---- the computer's own radios
    ie = S.beacon(b"TELLO-ABCDEF", "60601f112233")[36:-4]
    n = 2
    buf = ctypes.create_string_buffer(8 + n * ctypes.sizeof(pcradio.Bss) + len(ie))
    L = pcradio.BssList.from_buffer(buf)
    L.n = n
    for i, mhz in enumerate((2437, 5180)):
        a = ctypes.addressof(buf) + 8 + i * ctypes.sizeof(pcradio.Bss)
        e = pcradio.Bss.from_address(a)
        e.bssid[:] = bytes.fromhex("60601f112233")
        e.rssi, e.freq_khz, e.timestamp = -61, mhz * 1000, 5
        e.ie_offset, e.ie_size = ctypes.addressof(buf) + 8 + n * ctypes.sizeof(pcradio.Bss) - a, len(ie)
    ctypes.memmove(ctypes.addressof(buf) + 8 + n * ctypes.sizeof(pcradio.Bss), ie, len(ie))
    l = pcradio.read_bss_list(ctypes.addressof(buf))
    check("Windows Wi-Fi list: address, network name and Remote ID; 5 GHz is left out", ctypes.sizeof(pcradio.Bss) == 360 and len(l) == 1 and l[0][2]["tx"] == "60:60:1f:11:22:33" and l[0][2]["ssid"] == "TELLO-ABCDEF" and l[0][2]["remote_id"]["serial"].startswith("TEST"))
    fr = S.beacon()
    line = f"W,6,-70,{fr.hex()}\n"
    f = pcradio.esp32_line(line)
    check("ESP32 line: read, and a damaged one is refused", f and f["remote_id"]["serial"].startswith("TEST") and f["freq"] == 2437e6 and pcradio.esp32_line(line.replace("60601f", "60611f")) is None and pcradio.esp32_line("boot: hello") is None)
    msg = S.rid_pack()[1][0]
    f = pcradio.advert_frame("C0-FF-EE-11-22-33", "drone", -50, {"0000fffa-0000-1000-8000-00805f9b34fb": b"\x0d\x01" + msg})
    check("Bluetooth advertisement from the computer's own radio", f["remote_id"]["serial"].startswith("TEST") and f["tx"] == "c0:ff:ee:11:22:33" and f["random_addr"])
    src = pcradio.NoPluto(.01)
    src.side = types.SimpleNamespace(take=lambda: [pcradio.esp32_line(line)])
    got = []
    r = engine.run(src, Params(), on_block=lambda i: got.extend(w["alarm"] for w in i["windows"]), want_image=True, should_stop=lambda: len(got) >= 3)
    e = list(r["ids"].values())
    check("Without a Pluto, a Remote ID from another radio raises the alarm", any(got) and e and e[0]["serial"].startswith("TEST"))


if __name__ == "__main__":
    bad = []
    run(lambda n, ok: (bad.append(n) if not ok else None, print(("PASS  " if ok else "FAIL  ") + n, flush=True)))
    print("\nAll good" if not bad else f"\n{len(bad)} problem(s)")
    sys.exit(bool(bad))
