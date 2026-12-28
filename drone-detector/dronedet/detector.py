"""Burst finder, 15 kHz OFDM fingerprint, classification, and candidate tracking."""
import json
from functools import lru_cache
import os
import time
import numpy as np
from scipy import fft as sfft, ndimage as ndi
from . import droneid, wifi, ble, native, rc
from .dsp import extract, spectrum_of

HERE = os.path.dirname(__file__)
VENDORS = json.load(open(os.path.join(HERE, "drone_vendors.json"), encoding="utf8"))
_OUI = {k.lower(): v for k, v in VENDORS["oui"].items()}


def drone_vendor(fr):
    for m in (fr.get("tx") or "", fr.get("rx") or ""):      # an ACK names only the receiver, which still proves it is there
        v = _OUI.get(m[:8]) or _OUI.get(m[:10])              # some makers own only a sixteenth of a prefix
        if v and not fr.get("random_addr"):
            return v
    s = fr.get("ssid", "").lower()
    for p, v in VENDORS["ssid_prefix"].items():
        if s.startswith(p.lower()):
            return v + " (network name)"
    return None


def known_devices():
    """MAC addresses in known_devices.txt (one per line, # starts a comment): listed, but they raise no alarm by address"""
    try:
        with open(os.path.join(os.path.dirname(HERE), "known_devices.txt"), encoding="utf8") as f:
            return {q.split("#")[0].strip().lower().replace("-", ":") for q in f} - {""}
    except OSError:
        return set()


# ------------------------------------------------------------------ fingerprint
def _fold(p, e, T, w):
    """best prefix-window correlation over all symbol timings, folding at period T"""
    c, ce = np.r_[0, np.cumsum(p)], np.r_[0, np.cumsum(e)]
    a, b = c[w:] - c[:-w], ce[w:] - ce[:-w]
    n = -(-len(a) // T)
    A = np.zeros(n * T, complex)
    B = np.zeros(n * T)
    A[:len(a)], B[:len(b)] = a, b
    A, B = A.reshape(n, T), B.reshape(n, T)
    r = np.abs(A.sum(0)) / (B.sum(0) + 1e-3 * B.sum() / T + 1e-12)
    o = int(np.argmax(r))
    return float(r[o]), int((B[:, o] > 0).sum()), o


# name, label, subcarrier spacing, prefix ratio, natural rate (1024 or 64 carriers), narrowest and widest burst
FPS = [("ocusync", "OcuSync type (DJI, Autel, Herelink)", 15e3, 72 / 1024, 15.36e6, 0.5e6, 22e6),
       ("ocusync4", "DJI OcuSync 4", 30e3, 72 / 1024, 30.72e6, 1.2e6, 22e6),
       ("lightbridge", "DJI Lightbridge", 10937.5, 1 / 8, 11.2e6, 0.8e6, 12e6),
       ("wifi5", "5 MHz Wi-Fi", 78125., 1 / 4, 5e6, 3.0e6, 5.6e6),
       ("wifi10", "10 MHz Wi-Fi", 156250., 1 / 4, 10e6, 7.0e6, 9.8e6),
       # Mavic 2 control link, measured from recordings: 7 symbols of 69.27 us, one of them sent twice 5 symbols apart.
       # The impossible bandwidth range keeps it out of the burst test; only the channel scan can use it.
       ("ocusync2", "DJI OcuSync 2 control", 1e6 / 346.354, 0.2, 1.92e6, 1e9, 2e6)]
FP_LABEL = {f[0]: f[1] for f in FPS} | {"custom": "Custom pattern"}


def fingerprints(p, bw=None):
    l = [f for f in FPS if {"ocusync": p.fp_ocusync, "ocusync2": p.fp_ocusync, "ocusync4": p.fp_ocusync4, "lightbridge": p.fp_lightbridge}.get(f[0], p.fp_narrow_wifi) and (bw is None or f[5] <= bw <= f[6])]
    if p.custom_scs_khz > 0:
        k = p.custom_scs_khz * 1e3
        l.append(("custom", "Custom pattern", k, p.custom_cp_ratio, k * 1024 if k < 40e3 else k * 64, 0, 1e9))
    return l


def o4_prefix(x, fs, f, bw, t, dur):
    """True if a 30 kHz match really is a cyclic prefix. A prefix matches at one place in each symbol; frequency sweeps
    (LoRa) match almost everywhere. Typical match / best match is under 0.3 on real OcuSync 4 bursts and over 0.8 on sweeps."""
    r = rate_for(bw, 30.72e6)
    g = int(40e-6 * fs)
    s = x[max(0, int(t * fs) - g):int((t + dur) * fs) + g][:int(8e-3 * fs)]
    y = extract(s, fs, f, min(bw * 1.12 + 60e3, r * .98), r).astype(np.complex128)
    L = int(round(r / 30e3))
    cp = max(3, int(round(L * 72 / 1024)))
    w, T = max(3, int(round(cp * .9))), L + cp
    if len(y) < T + w + 4:
        return False
    P = np.abs(y) ** 2
    c, ce = np.r_[0, np.cumsum(y[L:] * np.conj(y[:-L]))], np.r_[0, np.cumsum((P[L:] + P[:-L]) / 2)]
    a, b = c[w:] - c[:-w], ce[w:] - ce[:-w]
    n = -(-len(a) // T) * T
    A, B = np.zeros(n, complex), np.zeros(n)
    A[:len(a)], B[:len(b)] = a, b
    A, B = A.reshape(-1, T).sum(0), B.reshape(-1, T).sum(0)
    q = np.abs(A) / (B + 1e-3 * B.sum() / T + 1e-12)
    return bool(np.median(q) < .5 * q.max())


def cp_test(y, fs, bw, scs=15e3, ratio=72 / 1024):
    """y: burst sampled at fs, a multiple of scs. Returns rho, control rho, evidence (-log10 p), symbols."""
    L = int(round(fs / scs))
    cp = max(3, int(round(L * ratio)))
    w = max(3, int(round(cp * 0.9)))
    if len(y) < L + cp + w + 4:
        return 0., 0., 0., 0
    y = y.astype(np.complex128)
    P = np.abs(y) ** 2

    def run(L):
        return _fold(y[L:] * np.conj(y[:-L]), (P[L:] + P[:-L]) / 2, L + cp, w)
    rho, k, _ = run(L)
    ctrl = 0.
    if rho > 0.3:                                        # the wrong-timing checks only matter for a match
        ctrl = max([run(int(L * f))[0] for f in (0.83, 0.91, 1.09, 1.17) if int(L * f) + cp + w + 4 < len(y)] or [0.])
    dof = max(1.5, k * w / fs * bw)                      # independent samples in the prefix sum
    trials = (L + cp) / max(1, fs / bw)
    ev = -(dof - 1) * np.log10(max(1e-12, 1 - min(rho, .99999) ** 2)) - np.log10(max(trials, 1))
    return rho, ctrl, float(max(ev, 0)), k


def rate_for(bw, base=15.36e6):
    """base * 2^k, at least 1.25 x the bandwidth"""
    r = base * 8
    while r / 2 >= 1.25 * bw and r / 2 >= base / 8:
        r /= 2
    return r


def deep_scan(x, fs, p, half_hz):
    """Prefix folding over a whole window: finds steady 15 kHz OFDM far below the noise."""
    out = []
    r, L, T, S = 7.68e6, 512, 548, 3840
    st = p.deep_step_mhz * 1e6
    lim = half_hz - 3e6
    if lim < 0 or len(x) / fs < 5e-3:
        return out
    X = spectrum_of(x)
    for f in np.arange(-(lim // st) * st, lim + 1, st):
        y = extract(x, fs, f, 5.6e6, r, X)
        # limiter in 10 us steps: strong bursts must not dominate the average
        a = np.sqrt(np.maximum(ndi.uniform_filter1d(np.abs(y) ** 2, 76), 1e-20))
        y = y / a
        z = {}
        for lag in (L, 470, 563):
            q = y[lag:] * np.conj(y[:-lag])
            n = len(q) // S
            if n < 6:
                break
            g = q[:n * S].reshape(n, S).sum(0)
            c = np.r_[0, np.cumsum(np.r_[g, g[:40]])]
            g = (c[36:36 + S] - c[:S])
            v = sum(np.roll(g, -int(round(k * S / 7))) for k in range(7))[:T + 4]
            m = np.abs(v)
            z[lag] = float(m.max() / (np.median(m) + 1e-12) * np.sqrt(np.log(2)) * 1.0)
        if len(z) == 3:
            out.append((f, z[L] ** 2 / np.log(10), z[L] / 0.8326, max(z[470], z[563]) / 0.8326))
    return out


@lru_cache(None)
def NOISE_GAIN(pct, dof=5.0):
    from scipy.stats import gamma
    return 1.0 / gamma.ppf(pct / 100.0, dof, scale=1 / dof)


# ------------------------------------------------------------------ bursts
def noise_floor(x, fs, p, passband, state=None):
    """noise per frequency from a sample of the block; state remembers the quietest seen in this recording,
    so a busy channel can't hide itself"""
    nf = sfft.next_fast_len(int(round(fs / 58.6e3)))
    if native.lib:
        return _remember(native.floor(x, fs, passband, nf, p.noise_pct, NOISE_GAIN(p.noise_pct)), state)
    nt = len(x) // nf
    step = max(3, nt // 260)
    k = np.arange(0, nt - 3, step)
    r = (k[:, None] + np.arange(3)).ravel()
    win = np.hanning(nf).astype(np.float32)
    S = sfft.fft(x[:nt * nf].reshape(nt, nf)[r] * win, axis=1)
    S = np.fft.fftshift(S.real ** 2 + S.imag ** 2, axes=1).reshape(len(k), 3, nf).mean(1)
    f = np.fft.fftshift(np.fft.fftfreq(nf, 1 / fs))
    S = ndi.uniform_filter1d(S[:, np.abs(f) <= passband], 3, axis=1, mode="nearest")
    fl = np.percentile(S, p.noise_pct, axis=0) * NOISE_GAIN(p.noise_pct)
    fl = ndi.median_filter(fl, 9, mode="nearest") + 1e-20
    return _remember(fl, state)


def _remember(fl, state):
    if state is not None:
        m = state.get("fl")
        state["fl"] = fl.copy() if m is None else np.minimum(fl, m * 1.05)
        fl = np.minimum(fl, state["fl"] * 2)
    return fl


def find_bursts(x, fs, p, passband, fl=None):
    nf = sfft.next_fast_len(int(round(fs / 58.6e3)))
    nt = len(x) // nf
    if nt < 8:
        return [], None
    win = np.hanning(nf).astype(np.float32)
    S = sfft.fft(x[:nt * nf].reshape(nt, nf) * win, axis=1)
    S = (S.real ** 2 + S.imag ** 2).astype(np.float32)
    S = np.fft.fftshift(S, axes=1)
    f = np.fft.fftshift(np.fft.fftfreq(nf, 1 / fs))
    S = S[:, np.abs(f) <= passband]
    f = f[np.abs(f) <= passband]
    raw = S
    S = ndi.uniform_filter(S, (3, 3), mode="nearest")
    if fl is None:
        fl = noise_floor(x, fs, p, passband)
    N = S / fl
    if p.dc_notch_khz:
        N[:, np.abs(f) < p.dc_notch_khz * 1e3] = 0
    mask = N > 10 ** (p.snr_db / 10)
    top = ndi.maximum_filter1d(S, 3, axis=0).max(1, keepdims=True)
    mask &= S > top * 10 ** (-p.dyn_range_db / 10)
    if p.dc_notch_khz:                         # bridge the notch so wide signals stay whole
        c = np.flatnonzero(np.abs(f) < p.dc_notch_khz * 1e3)
        if len(c) and c[0] > 0 and c[-1] + 1 < len(f):
            mask[:, c] = (mask[:, c[0] - 1] & mask[:, c[-1] + 1])[:, None]
    mask = ndi.binary_closing(np.pad(mask, 4), np.ones((2, 7)))[4:-4, 4:-4]
    lab, n = ndi.label(mask)
    dt, df = nf / fs, fs / nf
    out = []
    for i, sl in enumerate(ndi.find_objects(lab)):
        a, b = sl[0].start, sl[0].stop
        if (b - a) * dt < p.min_burst_us * 1e-6 or (sl[1].stop - sl[1].start) * df < p.min_bw_mhz * 0.7e6:
            continue
        m = lab[sl] == i + 1
        # core bandwidth: bins within 10 dB of the burst's own mean spectrum peak
        lo, hi = max(0, sl[1].start - 1), min(len(f), sl[1].stop + 1)
        ps = ndi.uniform_filter1d(raw[a:b, lo:hi].mean(0), 5)
        core = np.flatnonzero(ps > np.percentile(ps, 90) / 10)
        l, h = lo + core[0], lo + core[-1]
        bw = (h - l + 1) * df
        if bw < p.min_bw_mhz * 1e6:
            continue
        snr = 10 * np.log10(max(N[sl][m].mean(), 1e-9))
        out.append({"a": a, "b": b, "t": a * dt, "dur": (b - a) * dt, "f": float((f[l] + f[h]) / 2), "bw": float(bw),
                    "snr": float(snr), "fill": float(m.mean())})
    if len(out) > p.max_bursts:
        out = sorted(out, key=lambda q: -q["snr"])[:p.max_bursts]
    return sorted(out, key=lambda q: q["t"]), (raw, f, dt, nt)


def refine(y, fs):
    """trim to the burst's on-time using a smoothed envelope"""
    e = ndi.uniform_filter1d(np.abs(y) ** 2, max(3, int(6e-6 * fs)))
    on = np.flatnonzero(e > np.percentile(e, 80) * 0.25)
    return (int(on[0]), int(on[-1]) + 1) if len(on) else (0, len(y))


def shape_features(y, r, bw):
    """waveform statistics of one burst (also exported on the Features page)"""
    P = np.abs(y) ** 2
    mean = P.mean() + 1e-20
    n = min(len(y), 1 << 15)
    S = np.abs(sfft.fft(y[:n] * np.hanning(n))) ** 2
    f = np.abs(np.fft.fftfreq(n, 1 / r))
    S = ndi.uniform_filter1d(S, max(1, n // 256), mode="wrap")[f <= bw * 0.45] + 1e-20
    d = np.angle(y[1:] * np.conj(y[:-1])) * r / 2 / np.pi
    return {"papr": float(10 * np.log10(np.percentile(P, 99.9) / mean)), "kurt": float((P ** 2).mean() / mean ** 2),
            "flat": float(np.exp(np.log(S).mean()) / S.mean()) if len(S) else 0., "fdev": float(np.median(np.abs(d - np.median(d))) / 1e3)}


def analyse(x, fs, fc, b, p, budget):
    """classify one burst; adds kind, evidence and any decoded frames"""
    g = int(40e-6 * fs)
    i0 = max(0, int(b["t"] * fs) - g)
    i1 = min(len(x), int((b["t"] + b["dur"]) * fs) + g)
    s = x[i0:i1]
    if "us" in b:                                         # the C++ core has already measured this burst
        b.update(kind="other", frames=[])
        return classify(x, s, fs, fc, b, p, budget, i0, i1, g) if b["us"] else b
    b.update(rho=0., ctrl=0., ev=0., cv=0., fp=None, kind="other", frames=[])
    piece = int(p.max_burst_us * 1e-6 * fs)
    r = rate_for(b["bw"])
    y = extract(s[:piece], fs, b["f"], min(b["bw"] * 1.12 + 60e3, r * .98), r)
    u, v = refine(y, r)
    m = y[u:v]
    if len(m) < 20:
        return b
    b.update(shape_features(m, r, b["bw"]))
    b["us"] = len(m) / r * 1e6 if i1 - i0 <= piece else b["dur"] * 1e6
    m = np.abs(ndi.uniform_filter1d(m, 3))
    k = int(8e-6 * r)
    m = m[k:-k] if len(m) > 4 * k else m
    b["cv"] = float(m.std() / (m.mean() + 1e-12))
    hit = None
    for name, _, scs, ratio, base, _, _ in fingerprints(p, b["bw"]):
        if b["us"] < p.min_symbols * 1e6 / scs * (1 + ratio) - 8:
            continue
        q = rate_for(b["bw"], base)
        if q == r:
            z = y[u:v]
        else:
            z = extract(s[:piece], fs, b["f"], min(b["bw"] * 1.12 + 60e3, q * .98), q)[int(u * q / r):int(v * q / r)]
        t = cp_test(z, q, b["bw"], scs, ratio)
        if t[0] > b["rho"]:
            b["rho"], b["ctrl"] = t[0], t[1]
        if t[0] >= p.cp_min_rho and t[0] - t[1] >= p.cp_margin and (t[1] <= .65 * t[0] or (t[0] >= .9 and t[0] - t[1] >= .2)) and t[2] >= p.cp_min_evidence and (hit is None or t[2] > hit[1][2]):
            hit = (name, t)
    if hit:
        b["fp"], (b["rho"], b["ctrl"], b["ev"], _) = hit
    return classify(x, s, fs, fc, b, p, budget, i0, i1, g)


def plain_wifi(s, fs, f):
    """True if a 10 MHz Wi-Fi match is ordinary Wi-Fi: that repeats after 3.2 us, the half-speed kind after 6.4 us"""
    y = extract(s, fs, f, 9e6, 20e6)
    y = y[slice(*refine(y, 20e6))]
    if len(y) < 256:
        return False
    a, b = (abs(np.vdot(y[:-n], y[n:])) for n in (64, 128))
    return bool(a > b)


def classify(x, s, fs, fc, b, p, budget, i0, i1, g):
    """name the burst and decode what it carries"""
    if b.get("fp") == "ocusync4" and not o4_prefix(x, fs, b["f"], b["bw"], b["t"], b["dur"]):
        b["fp"] = None
    if b.get("fp") == "wifi10" and p.wifi_reject and plain_wifi(s[:int(8e-3 * fs)], fs, b["f"]):
        b["fp"] = None
    if b.get("fp"):
        b["kind"] = "drone_wifi" if b["fp"].startswith("wifi") else "drone_control" if b["bw"] < 3e6 else "drone_video"
        if b["fp"] == "ocusync" and p.dec_droneid and 5e6 < b["bw"] < 13e6 and 450 < b["us"] < 800:
            a = max(0, i0 - g)
            d, z = droneid.decode(x[a:i1 + g], fs, b["f"], p.turbo_iters, p.zc_min)
            b["zc"] = z
            if z >= max(p.zc_min, 0.4):
                b["kind"] = "drone_id"
            if d:
                b["frames"].append(d)
        if b["kind"] == "drone_wifi" and p.dec_wifi and budget[0] > 0:
            budget[0] -= 1
            b["frames"] = wifi.decode_burst(s[:int(8e-3 * fs)], fs, b["f"], 9e6 if b["fp"] == "wifi10" else 4.4e6)
        return b
    fa = fc + b["f"]
    if p.dec_ble and b["bw"] < 2.4e6 and b["us"] < 500:
        b["frames"] = ble.decode_burst(s, fs, b["f"], fa)
        if b["frames"]:
            b["kind"] = "bluetooth"
            return b
    if p.dec_rc and b["bw"] <= 2.6e6 and b["us"] >= 130 and budget[1] > 0:
        budget[1] -= 1
        b["frames"] = rc.decode_burst(s[:int(8e-3 * fs)], fs, b["f"], b["bw"], b["us"], fa)
        if b["frames"]:
            return as_remote(b, p)
    if b["bw"] > 3.2e6:
        c = b["f"]
        wide = b["bw"] > 11e6
        lo, hi = c - b["bw"] / 2, c + b["bw"] / 2
        half = min(fs * .45, 9.5e6) if fs < 21e6 else fs / 2
        cut = max(-lo, hi) > half - .7e6 and b["bw"] > 5e6 and 2.40e9 < fa < 2.49e9
        if cut and b["bw"] < 16e6:                     # one side is outside the view: take the centre from the other side
            c, wide = (lo + 8.4e6 if hi > -lo else hi - 8.4e6), True
            fa = fc + c
        if wide and 2.40e9 < fa < 2.49e9:              # snap to the Wi-Fi channel grid
            c = 2407e6 + 5e6 * round((fa - 2407e6) / 5e6) - fc
        if wide or b["fill"] > 0.5:
            b["kind"] = "wifi" if wide else "other"
        if p.dec_wifi and budget[0] > 0 and b["us"] > 24 and abs(c) + (2e6 if wide else 0) < fs / 2:     # Wi-Fi repeats its data over the band, so two thirds of it is enough
            budget[0] -= 1
            b["frames"] = wifi.decode_burst(s[:int(8e-3 * fs)], fs, c, 17e6 if wide else b["bw"])
            if b["frames"]:
                b["kind"] = "wifi"
        return b
    if b["bw"] <= p.bt_max_bw_mhz * 1e6 and b["cv"] <= p.bt_max_cv:
        b["kind"] = "bluetooth"
    elif b["bw"] < 3.2e6 and b["fill"] > 0.5 and b["snr"] >= p.hop_min_snr and b["us"] >= p.hop_min_us:
        b["kind"] = "hopper?"
    return b


def as_remote(b, p):
    """the bit pattern is far too long to match by chance, so one hit counts as full evidence"""
    b.update(kind="drone_rc" if p.rc_alarms else "rc", ev=p.evidence_cap if p.rc_alarms else 0., rc=b["frames"][0]["rc"], fp=None)
    return b


# ------------------------------------------------------------------ tracker
LABEL = {"drone_control": "Drone control link", "drone_video": "Drone video link", "drone_wifi": "Drone Wi-Fi link",
         "drone_id": "DJI DroneID broadcast", "drone_weak": "Weak drone video link (below noise)",
         "drone_rc": "Hobby remote control", "drone_analog": "FM video transmitter", "rc": "Hobby remote control (alarm off)",
         "wifi": "Wi-Fi", "bluetooth": "Bluetooth", "hopper?": "Unknown narrowband hopper", "other": "Unclassified"}


FLIGHT = ("lat", "lon", "altitude_m", "height_m", "heading", "course", "speed_ms", "v_north", "v_east", "v_up", "pitch", "roll", "pilot_lat", "pilot_lon", "home_lat", "home_lon",
          "gps_time", "state", "operator_id", "description", "ua_type", "encrypted", "session")


def flight(e):
    """everything an identity says about the flight itself"""
    return {k: e[k] for k in FLIGHT if e.get(k) is not None}


class Tracker:
    """groups bursts into emitters, scores each decision window, applies the M-of-N rule"""

    def __init__(self, p):
        self.p, self.c, self.win, self.ids = p, {}, [], {}
        self.hist, self.mac, self.rows, self.last_id = [], [], [], -1e9
        self.known = known_devices()
        self.m, self.since, self.hold = p.confirm_m, 10**9, p.hold_n
        self.nets = []                                           # (time, network, channel) of recent 802.15.4 frames
        self.fired = set()                                       # patterns that met the alarm rule at least once
        self.pool, self.seen, self.nw = p.pool_n, [], 0          # matches of the last few windows, per pattern

    def _key(self, b):
        if b["kind"] in ("wifi", "bluetooth", "other"):
            return b["kind"]
        if b["kind"] == "hopper?":
            return f"hopper {round(b['bw'] / 4e5)} {round(np.log(max(b['us'], 1)) / .12)}"
        return b["kind"] + (" " + (b.get("fp") or b.get("rc")) if b.get("fp") or b.get("rc") else "")

    def hopper(self, b, t, f):
        """a home Zigbee network stays on one channel. One network number on two channels within 5 s is a hopping remote (Yuneec)"""
        ch = round((f - 2405e6) / 5e6)
        self.nets = [n for n in self.nets if t - n[0] < 5.][-200:] + [(t, b["net"], ch)]
        if any(n == b["net"] and c != ch for _, n, c in self.nets):
            b["frames"] = [{"type": "RC remote", "frame": "IEEE 802.15.4", "rc": "802.15.4 hopping remote", "id": b["net"], "check": True}]
            as_remote(b, self.p)

    def add(self, b, t0, fc, score=True):
        if b.get("net") and self.p.dec_rc:
            self.hopper(b, t0 + b["t"], fc + b["f"])
        k = self._key(b)
        c = self.c.setdefault(k, {"kind": b["kind"], "fp": b.get("fp"), "rc": b.get("rc"), "n": 0, "freqs": {}, "t": [], "on": 0., "seq": [], "cv": [], "papr": [], "kurt": [], "flat": [], "fdev": [], "snr": [], "rho": [], "ctrl": [], "us": [], "bw": [], "ev": 0.,
                                  "first": t0 + b["t"], "last": 0., "peak": 0., "alarm": False})
        c["n"] += 1
        c["t"].append(t0 + b["t"])
        c["on"] += b["dur"]
        if len(self.rows) < 50000:
            self.rows.append((t0 + b["t"], k, (fc + b["f"]) / 1e6, b["bw"] / 1e6, b.get("us", 0.), b["snr"], b.get("cv", 0.), b.get("papr", 0.), b.get("kurt", 0.),
                              b.get("flat", 0.), b.get("fdev", 0.), b.get("rho", 0.), b.get("ctrl", 0.), b.get("ev", 0.), b.get("fp") or ""))
        q = round((fc + b["f"]) / 1e6)
        c["freqs"][q] = c["freqs"].get(q, 0) + 1
        c["seq"].append(q)
        for n in ("cv", "papr", "kurt", "flat", "fdev", "snr", "rho", "ctrl", "us", "bw"):
            if len(c[n]) < 4000:
                c[n].append(b.get(n, 0.))
        c["last"] = t0 + b["t"]
        c["ev"] += min(b.get("ev", 0.), self.p.evidence_cap) if b["kind"].startswith("drone") else 0
        for f in b.get("frames", []):
            self.add_id(f, t0 + b["t"], b)

    def add_id(self, f, t, b):
        rid = f.get("remote_id")
        ven = None
        if f.get("type") == "DJI DroneID":
            key, cls = "DroneID " + (f.get("serial") or f.get("message", "")), "DroneID"
        elif f.get("type") == "RC remote":
            key, cls = f"RC {f['rc']} {f['id']}", "Remote control"
        else:
            ven = drone_vendor(f)
            key, cls = (f.get("tx") or "to " + f.get("rx", "?")), "BLE" if f.get("phy", "").startswith("BLE") else "Wi-Fi"
            if rid:
                key, cls = f"RID {f.get('tx') or rid.get('serial')}", rid["type"]     # Bluetooth sends one field per message
        e = self.ids.setdefault(key, {"class": cls, "n": 0, "first": t, "vendor": ven, "types": {}})
        e["n"] += 1
        e["last"], e["wall"] = t, time.time()
        e["snr"] = b.get("snr")
        for k, v in f.items():
            if k not in ("t", "remote_id", "frame", "type") and v not in (None, ""):
                e[k] = v
        if rid:
            e.update({k: v for k, v in rid.items() if k != "type" and v is not None})
        now = {**f, **(rid or {})}
        if "speed_ms" in now and "course" in now and now["course"] is None:
            e.pop("course", None)                                   # it stopped moving, so the old direction of travel no longer holds
        if now.get("lat") is not None:
            tr = e.setdefault("track", [])
            if not tr or tr[-1][1:3] != (now["lat"], now["lon"]):
                tr.append((time.time(), now["lat"], now["lon"], now.get("height_m")))
                del tr[:-2000]
        ty = f.get("frame") or f.get("message") or "telemetry"
        e["types"][ty] = e["types"].get(ty, 0) + 1

    def close_window(self, t0, t1, bursts, weak):
        """bursts/weak: detections falling in this window. Returns the window record."""
        p = self.p
        # A lone match can be chance, so matches of the same pattern are counted over the last few windows.
        # A hobby remote whose packet passed its checksum can't be chance and counts as enough by itself.
        now_ = {}
        for b in bursts:
            if b["kind"].startswith("drone"):
                sure = b["kind"] == "drone_id" or b.get("sync") or any(f.get("check") for f in b["frames"])
                q = now_.setdefault(b.get("fp") or b.get("rc") or b["kind"], [0, 0.])
                q[0] += p.alarm_min_bursts if sure else 1
                q[1] += max(p.alarm_min_score, p.evidence_cap) if sure else min(b["ev"], p.evidence_cap)
        for w in weak:                                              # one of these already averages 20 ms of signal
            q = now_.setdefault("ocusync", [0, 0.])
            q[0] += p.alarm_min_bursts
            q[1] += min(w["ev"], p.evidence_cap)
        self.nw += 1
        self.seen = [q for q in self.seen if q[0] > self.nw - self.pool] + [(self.nw, k, *v) for k, v in now_.items()]
        score, n = 0., 0
        for k in now_:                                              # only patterns heard in this window can raise the alarm
            a, b_ = sum(q[3] for q in self.seen if q[1] == k), sum(q[2] for q in self.seen if q[1] == k)
            if b_ >= p.alarm_min_bursts and a >= p.alarm_min_score:
                self.fired.add(k)
            if (b_ >= p.alarm_min_bursts and a >= p.alarm_min_score, a) > (n >= p.alarm_min_bursts and score >= p.alarm_min_score, score):
                score, n = a, b_
        idhit = any((f.get("type") == "DJI DroneID" or f.get("remote_id")) for b in bursts for f in b["frames"])
        if idhit:
            self.last_id = t1
        idhit = idhit or t1 - self.last_id <= p.id_hold_ms / 1e3 + 1e-6
        self.mac.append(sum(bool(drone_vendor(f)) for b in bursts for f in b["frames"]
                            if f.get("type") != "DJI DroneID" and (f.get("tx") or f.get("rx")) not in self.known and (p.ble_mac_alarms or not str(f.get("phy", "")).startswith("BLE"))))
        rec = self.mac[-p.confirm_n:]
        machit = sum(rec) >= p.mac_min_frames and sum(v > 0 for v in rec) >= self.m
        hop = 0
        if p.hopper_alarms:
            g = {}
            for b in bursts:
                if b["kind"] == "hopper?":
                    g.setdefault(self._key(b), []).append(round(b.get("fabs", b["f"]) / 1e6))
            hop = max([len(v) for v in g.values() if len(v) >= p.hop_min_count and len(set(v)) >= p.hop_min_freqs] or [0])
        hit = (score >= p.alarm_min_score and n >= p.alarm_min_bursts) or hop > 0
        now = (idhit and p.id_alarms) or (machit and p.mac_alarms)
        self.hist.append(hit)
        alarm = bool(now or sum(self.hist[-p.confirm_n:]) >= self.m)
        self.since = 0 if alarm else self.since + 1
        alarm = self.since <= self.hold
        w = {"t0": t0, "t1": t1, "score": round(score, 1), "n": n, "hit": bool(hit or now), "id": bool(idhit), "mac": bool(machit),
             "alarm": alarm}
        self.win.append(w)
        return w

    def decoded(self):
        """what was read, split into the three kinds of identity"""
        o = {"droneid": [], "mac": [], "remoteid": [], "rc": [], "other_macs": 0}
        macs = {}
        for k, e in list(self.ids.items()):
            if e["class"] == "DroneID":
                o["droneid"].append({"id": e.get("serial") or "", "name": e.get("model") or "", "n": e["n"], "height": e.get("height_m"), **flight(e),
                                     "note": e.get("note") or ("encrypted, no position can be read" if e.get("encrypted") else "" if e.get("inner_crc_ok") else "position data failed its own check")})
            elif e["class"] == "Remote control":
                o["rc"].append({"id": ("ID " + e["id"]) if e.get("id") else e["rc"], "name": e["rc"], "n": e["n"], "note": e.get("note") or (f"sent by the {e['side']}" if e.get("side") else "")})
            elif e["class"] in ("Wi-Fi", "BLE"):
                m = k.removeprefix("to ")
                if not e.get("vendor"):
                    o["other_macs"] += k == m
                    continue
                q = macs.setdefault(m, {"id": m, "name": "", "n": 0, "ssid": ""})
                q["n"] += e["n"]
                q["name"] = q["name"] or e["vendor"]
                q["ssid"] = q["ssid"] or e.get("ssid") or ""
            else:
                o["remoteid"].append({"id": e.get("serial") or k, "name": e["class"], "n": e["n"], "height": e.get("height_m"), **flight(e), "note": e.get("via") or ""})
        o["mac"] = sorted(macs.values(), key=lambda q: -q["n"])
        return o

    def trim(self, before):
        """live mode: forget what is older than this, so an alarm can clear and memory stays small"""
        self.c = {k: c for k, c in self.c.items() if c["last"] >= before}
        self.ids = {k: e for k, e in self.ids.items() if e["last"] >= before}
        while self.win and self.win[0]["t1"] < before:
            self.win.pop(0)
        for c in self.c.values():
            if len(c["t"]) > 6000:
                for n in ("t", "seq", "cv", "papr", "kurt", "flat", "fdev", "snr", "rho", "ctrl", "us", "bw"):
                    c[n] = c[n][-3000:]
        self.hist, self.mac = self.hist[-100:], self.mac[-100:]
        if len(self.rows) >= 50000:
            self.rows = self.rows[-25000:]

    def features(self):
        """one row per signal type: median burst features plus how it behaves over time"""
        out, T = [], max(1e-6, self.win[-1]["t1"] - self.win[0]["t0"]) if self.win else 1.
        for k, c in self.c.items():
            med = lambda n: float(np.median(c[n])) if c[n] else None
            t = np.sort(c["t"])
            g = np.diff(t)
            hops = sum(a != b for a, b in zip(c["seq"], c["seq"][1:]))
            out.append({"label": (FP_LABEL[c["fp"]] + ": " if c.get("fp") else c["rc"] + ": " if c.get("rc") else "") + LABEL[c["kind"]], "drone": c["kind"].startswith("drone"), "bursts": c["n"],
                        "bw": med("bw") / 1e6, "us": med("us"), "us_sd": float(np.std(c["us"])), "snr": med("snr"), "cv": med("cv"), "papr": med("papr"), "kurt": med("kurt"),
                        "flat": med("flat"), "fdev": med("fdev"), "rho": med("rho"), "ctrl": med("ctrl"), "ev": c["ev"] / max(1, c["n"]), "rate": c["n"] / T,
                        "gap": float(np.median(g) * 1e3) if len(g) else None, "duty": min(1., c["on"] / T), "nfreq": len(c["freqs"]),
                        "span": max(c["freqs"]) - min(c["freqs"]), "hops": hops / T})
        return sorted(out, key=lambda q: (not q["drone"], -q["bursts"]))

    @property
    def has_id(self):
        return any(w["id"] for w in self.win) and self.p.id_alarms

    def candidates(self):
        p, out = self.p, []
        nwin = max(1, len(self.win))
        mac_alarm = p.mac_alarms and any(w["mac"] for w in self.win)
        for k, c in self.c.items():
            med = lambda n: float(np.median(c[n])) if c[n] else 0.
            kind = c["kind"]
            drone = kind.startswith("drone")
            if kind == "hopper?" and (c["n"] < p.hop_min_count or len(c["freqs"]) < p.hop_min_freqs):
                continue
            alarmed = any(w["alarm"] for w in self.win)
            if drone:
                verdict = "DRONE" if alarmed and ("ocusync" if kind == "drone_weak" else c.get("fp") or c.get("rc") or kind) in self.fired else "possible"
                why = f"matches the {FP_LABEL.get(c['fp'], 'DJI')} symbol pattern at {med('rho'):.2f} (wrong-timing check {med('ctrl'):.2f})"
                if c.get("fp") == "ocusync2":
                    why = f"contains the exact sync sequence of DJI's OcuSync 2 control link, twice in every burst (timing match {med('rho'):.2f})"
                if verdict == "possible" and kind != "drone_weak":
                    why += ". Not enough matches close together for an alarm"
                if kind == "drone_rc":
                    why = f"contains the fixed bit pattern of {c['rc']}. The remote sends this, so the pilot is likely nearby"
                if kind == "drone_analog":
                    why = "steady FM signal that repeats with every picture line. Older FPV drones send this, and so do wireless cameras"
                if kind == "drone_weak":
                    why = f"steady 15 kHz pattern {med('rho'):.1f}x background, below the noise"
            elif kind == "hopper?":
                verdict, why = "possible", "repeating hopper that is neither Bluetooth-like nor DJI-like; could be RC, Zigbee or Bluetooth EDR"
            else:
                verdict = "ruled out"
                why = {"wifi": "20 MHz wide Wi-Fi shape, no drone fingerprint", "bluetooth": "narrow, constant-envelope bursts",
                       "other": "no repeating drone-like structure", "rc": "hobby remote, but rc_alarms is off"}[kind]
            out.append({"key": k, "label": (FP_LABEL[c["fp"]] + ": " if c.get("fp") else c["rc"] + ": " if c.get("rc") else "") + LABEL[kind], "kind": kind, "strong": drone, "verdict": verdict, "why": why, "bursts": c["n"],
                        "freqs": sorted(c["freqs"], key=lambda q: -c["freqs"][q])[:8], "nfreq": len(c["freqs"]), "snr": med("snr"), "rho": med("rho"),
                        "ctrl": med("ctrl"), "us": med("us"), "bw": med("bw") / 1e6, "score": round(c["ev"], 1),
                        "per_window": round(c["ev"] / nwin, 1), "first": c["first"], "last": c["last"]})
        for k, e in self.ids.items():
            if e["class"] == "Remote control":
                continue                                            # already listed as a signal
            if e.get("vendor") or e["class"] not in ("Wi-Fi", "BLE"):
                strong = e["class"] not in ("Wi-Fi", "BLE")
                quiet = k.removeprefix("to ") in self.known or (e["class"] == "BLE" and not p.ble_mac_alarms)
                out.append({"key": k, "label": f"{e['class']}: {e.get('model') or e.get('vendor') or e.get('serial') or e.get('note') or ''}" + ("" if strong else f" {k.removeprefix('to ')}"), "kind": "id", "strong": True,
                            "verdict": "DRONE" if (strong and p.id_alarms) or (mac_alarm and not quiet and e["n"] >= p.mac_min_frames) else "possible", "bursts": e["n"], "freqs": [], "nfreq": 0, "snr": e.get("snr") or 0,
                            "rho": 0, "ctrl": 0, "us": 0, "bw": 0, "score": 0, "per_window": 0, "first": e["first"], "last": e["last"],
                            "why": "decoded identity with valid checksum" if strong else ("address belongs to a drone maker, but it is in known_devices.txt or Bluetooth alarms are off, so it does not raise the alarm" if quiet else "MAC address or network name belongs to a drone maker") + ("" if e["n"] >= p.mac_min_frames else " (only a few frames)")})
        o = {"DRONE": 0, "possible": 1, "ruled out": 2}
        return sorted(out, key=lambda q: (o[q["verdict"]], -q["score"], -q["bursts"]))
