"""python tests/selftest.py  - checks every decoder and the detector on generated signals and any test_clips."""
import glob
import os
import sys
R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [R, os.path.join(R, "tests")]
import numpy as np
import synth as S
from dronedet import ble, detector as D, engine, iqio, live, wifi
from dronedet.params import Params

bad = 0


def check(n, ok):
    global bad
    bad += not ok
    print(("PASS  " if ok else "FAIL  ") + n)


class Mem:
    def __init__(s, x, fs, fc=2437e6):
        s.x, s.fs, s.fc, s.half, s.n, s.duration = x, fs, fc, fs / 2, len(x), len(x) / fs

    def blocks(s, n, a, b):
        for i in range(a, min(b, s.n), n):
            yield i, s.x[i:min(i + n, b)].astype(np.complex64)


if __name__ == "__main__":
    fs = 30e6
    for n, s, r in (("Wi-Fi OFDM beacon + MAC + Remote ID", S.ofdm6(S.beacon()), 20e6), ("Wi-Fi DSSS beacon + MAC + Remote ID", S.dsss1(S.beacon()), 22e6)):
        x = S.place(S.noise(int(5e-3 * fs), .1), s, r, fs, 1e-3, 3.01e6)
        f = wifi.decode_burst(x, fs, 3e6, 17e6)
        check(n, bool(f) and f[0]["tx"] == "60:60:1f:11:22:33" and f[0]["remote_id"]["serial"].startswith("TEST"))
    ad = bytes([30, 0x16, 0xFA, 0xFF, 0x0D, 1]) + S.rid_pack()[1][0]
    f = ble.decode_burst(S.place(S.noise(int(2e-3 * fs), .1), S.ble_adv(ad), 8e6, fs, 1e-3, -11e6), fs, -11e6, 2426e6)
    check("Bluetooth LE Remote ID", bool(f) and "remote_id" in f[0])
    r = engine.run(Mem(S.remote_id_example(), fs), Params())
    e = list(r["ids"].values())
    check("Remote ID from the official library, Wi-Fi and Bluetooth", r["alarm"] and len(e) == 2 and all(
        q.get("serial") == "1581F0EXAMPLE0000001" and abs(q["lat"] - 18.5204) < 1e-5 and abs(q["pilot_lat"] - 18.519) < 1e-5 for q in e))
    rng = np.random.default_rng(5)
    for n, mk, want in (("DJI-style hopper raises an alarm", lambda: S.lte_burst(72, 7, rng), True), ("Mavic 2 style control link raises an alarm", lambda: S.mavic2_burst(rng), None), ("Bluetooth alone does not", lambda: None, False)):
        x = S.noise(int(1.0 * fs), .3, 7)
        for t in np.arange(.002, .99, .012):
            b = mk()
            x = S.place(x, S.bt_burst(1250, rng) if b is None else b, 8e6 if b is None else 1.92e6 if want is None else 15.36e6, fs, t, rng.uniform(-12e6, 12e6), .5)
        check(n, engine.run(Mem(x, fs), Params())["alarm"] == (want is None or want))
    def o4(x, t, f):                                     # 30 kHz OFDM: the 15 kHz burst played twice as fast
        return S.place(x, S.lte_burst(150, 14, rng), 30.72e6, fs, t, f, .5)

    def chirp(x, t, f):                                  # 1 MHz wide frequency sweeps, like a LoRa telemetry radio
        k = np.arange(int(1.3e-3 * 8e6)) % int(.63e-3 * 8e6) / 8e6
        return S.place(x, np.exp(2j * np.pi * np.cumsum(-.5e6 + 1e6 / .63e-3 * k) / 8e6), 8e6, fs, t, f, .7)
    for n, mk, want in (("DJI O4 style 30 kHz link raises an alarm", o4, True), ("1 MHz frequency sweeps are not taken for DJI O4", chirp, False)):
        x = S.noise(int(1.0 * fs), .3, 11)
        for t in np.arange(.002, .99, .012):
            x = mk(x, t, rng.uniform(-10e6, 10e6))
        r = engine.run(Mem(x, fs), Params({"dec_rc": 0}))
        check(n, r["alarm"] == want)
    x = S.noise(int(1.0 * fs), .1, 12)                    # something from DJI advertising over Bluetooth, no Remote ID
    for t in np.arange(.01, .99, .1):
        x = S.place(x, S.ble_adv(bytes([15, 9]) + b"DJI-AIR3S-TEST", addr="e47a2c112233", random=False), 8e6, fs, t, -11e6)
    keep = D.known_devices
    for known in (set(), {"e4:7a:2c:11:22:33"}):
        D.known_devices = lambda: known
        r = engine.run(Mem(x, fs), Params())
        seen = any("DJI-AIR3S-TEST e4:7a:2c:11:22:33" in c["label"] for c in r["candidates"])
        check("DJI Bluetooth name is read; " + ("a device in known_devices.txt raises no alarm" if known else "an unknown one raises an alarm"), seen and r["alarm"] == (not known))
    D.known_devices = keep
    for n, rate, want in (("ordinary Wi-Fi is rejected", 20e6, True), ("half-speed 10 MHz Wi-Fi is kept", 10e6, False)):
        check("10 MHz Wi-Fi check: " + n, D.plain_wifi(S.place(S.noise(int(2e-3 * fs), .1), S.ofdm6(S.beacon()), rate, fs, 2e-4, 0.), fs, 0.) == want)
    from dronedet import session as app
    class Broken:                                        # worker processes that run out of memory
        def submit(s, *a):
            raise OSError(1455, "The paging file is too small")

        def shutdown(s, **k):
            pass
    import tempfile, time
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, "drone_20MSps_2437MHz.cf32")
        S.noise(2_000_000, .1).astype(np.complex64).tofile(f)
        app.PLAYER.cores, app.ROOT = lambda n: (Broken(), 2), d
        e = app.Evaluator()
        e.start({"ids": [f]})
        while e.state == "running":
            time.sleep(.1)
        check("Accuracy test carries on in one process when the workers fail", e.state == "done" and not e.res[0].get("error") and bool(e.res[0]["windows"]))
    class Quiet(live.LiveSource):                        # a Wi-Fi drone that only announces its name, once per snapshot
        def open(s):
            s.k = 0

        def close(s):
            pass

        def grab(s, fc, n):
            s.k += 1
            return S.place(S.noise(n, .1, s.k), S.dsss1(S.beacon(name, mac, rid=False)), 22e6, s.fs, .02, 2437e6 - fc).astype(np.complex64)
    for name, mac, want in ((b"TELLO-ABCDEF", "021122334455", True), (b"HomeRouter", "001122334455", False)):
        got = []
        engine.run(Quiet([2437e6], 20e6, .05), Params(), on_block=lambda i: got.extend(w["alarm"] for w in i["windows"]), should_stop=lambda: len(got) >= 3)
        check(f"Live: a single beacon from {name.decode()} " + ("raises an alarm" if want else "does not"), any(got) == want)
    import rcsynth
    class Remote(live.LiveSource):                       # a hobby remote hopping over the band, seen through the Pluto's snapshots
        def open(s):
            s.k, s.r = 0, np.random.default_rng(7)

        def close(s):
            pass

        def grab(s, fc, n):
            x = S.noise(n, 1., s.k).astype(np.complex64)
            for i in range(int(n / s.fs / per)):
                q = fn(s.r)
                f, a = grid[0] + grid[1] * s.r.integers(*grid[2:]) - fc, int((i * per + 2e-4) * s.fs)
                if abs(f) < 8.8e6 and a + len(q) < n:
                    x[a:a + len(q)] += 10 ** .8 * np.sqrt(2 * bw / s.fs) * q * np.exp(2j * np.pi * f / s.fs * np.arange(len(q)))
            s.k += 1
            return x.astype(np.complex64)
    for name, (fn, ms, bw) in rcsynth.ALL.items():
        got, per, ids, grid = [], ms / 1e3, set(), (2407.5e6, 2e6, 0, 31) if name == "Futaba T-FHSS Air" else (2400.4e6, 1e6, 8, 74)

        def see(i):
            got.extend(w["alarm"] for w in i["windows"])
            ids.update(q["name"] for q in i["tracker"].decoded()["rc"])
        engine.run(Remote([2429.5e6, 2444.5e6], 20e6, .05), Params(), on_block=see, should_stop=lambda: len(got) >= 6)
        check(f"Live: {name} remote is recognised", any(got) and ids == {name.removesuffix(" 50 Hz").removesuffix(" (header only)").removesuffix(" (325 kb/s)")})
    # Wi-Fi 6 with a 3.2 us guard interval: same timing as DJI's 5 MHz Wi-Fi
    class Wifi6(live.LiveSource):
        def open(s):
            s.r = np.random.default_rng(3)

        def close(s):
            pass

        def grab(s, fc, n):
            x, t = S.noise(n, .1, 1).astype(np.complex64), 2000
            while t < n - 1000:
                q = S.wifi6(s.r, s.r.choice([.3, .8, 2.]), int(s.r.choice([242, 106, 52])))[:n - t]
                x[t:t + len(q)] += (2 * q * np.exp(2j * np.pi * (2437e6 - fc) / s.fs * np.arange(t, t + len(q)))).astype(np.complex64)
                t += len(q) + int(s.r.uniform(2000, 30000))
            return x
    got = []
    engine.run(Wifi6([2437e6, 2442e6], 20e6, .05), Params(), on_block=lambda i: got.extend(w["alarm"] for w in i["windows"]), should_stop=lambda: len(got) >= 6)
    check("Live: busy Wi-Fi 6 raises no alarm", not any(got))
    class Leaves(live.LiveSource):                       # a drone that flies away after 2 s of received signal
        def open(s):
            s.k = 0

        def close(s):
            pass

        def grab(s, fc, n):
            s.k += 1
            x = S.noise(n, .3, s.k)
            if s.k <= 40:
                for t in (.004, .016, .028, .040):
                    x = S.place(x, S.lte_burst(72, 7, rng), 15.36e6, s.fs, t, rng.uniform(-8e6, 8e6), .5)
            return x.astype(np.complex64)
    seen = []
    engine.run(Leaves(live.SCAN, 20e6, .05), Params({"dec_wifi": 0}), on_block=lambda i: seen.extend(w["alarm"] for w in i["windows"]), should_stop=lambda: len(seen) >= 85)
    check("Live scan: alarm starts, then clears after the drone leaves", any(seen[:2]) and all(seen[2:40]) and not any(seen[-10:]))
    # automatic gain next to a strong transmitter, on a stand-in for the Pluto's receiver
    class Radio:
        def __init__(s):
            s.rx_hardwaregain_chan0, s.rx_lo, s.level, s.r = 40, 0, 0.0, np.random.default_rng(5)

        def rx_destroy_buffer(s):
            pass

        def rx(s):
            x = 2.0 * (s.r.standard_normal(s.rx_buffer_size) + 1j * s.r.standard_normal(s.rx_buffer_size))
            x[5000:9000] += s.level                          # one short, strong burst
            x *= 10 ** (s.rx_hardwaregain_chan0 / 20) / 10
            return np.clip(x.real, -2048, 2047) + 1j * np.clip(x.imag, -2048, 2047)
    u = live.PlutoSource(auto=True)
    u.sdr, u.skip, radio = Radio(), 100, None
    radio, u.sdr.rx_buffer_size = u.sdr, int(u.dwell * u.fs) + u.skip
    n = int(u.dwell * u.fs)
    radio.level = 0.0
    for _ in range(12):
        u.grab(2437e6, n)
    check("Auto gain: climbs on a quiet channel", u.gain >= 55)
    radio.level = 300.0
    u.grab(2437e6, n)
    check("Auto gain: a strong burst is received again without clipping", u.clip <= live.CLIP_BAD and u.gain < 40)
    u.grab(2460.8e6, n)
    check("Auto gain: each channel keeps its own gain", u.gains[2437e6] < 40 and u.gains[2460.8e6] <= live.AGC_START)
    u.half = 9.5e6
    sys.path.insert(0, os.path.join(R, "tests"))
    import newtest
    newtest.run(check)
    ids = [f"D/RFUAV/DJI MINI3/DJI MINI3/VTSBW={b}/pack2_{i}-{i + 1}s.iq" for b in (10, 20) for i in range(4)]
    sp = iqio.splits(ids)
    check("RFUAV split: every folder has development and reserved files", [sp[i] for i in ids] == ["dev", "dev", "test", "test"] * 2)
    for p in sorted(glob.glob(os.path.join(R, "test_clips", "*"))):
        t = iqio.label(p)["truth"]
        if t is not None:
            check(os.path.basename(p) + (" -> drone" if t else " -> clean"), engine.run(iqio.Source(p), Params())["alarm"] == bool(t))
    print("\nAll good" if not bad else f"\n{bad} problem(s)")
    sys.exit(bool(bad))
