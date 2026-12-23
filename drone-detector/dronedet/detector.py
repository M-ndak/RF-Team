"""Burst finder, 15 kHz OFDM fingerprint, classification, and candidate tracking."""
import json
import os
import numpy as np
from scipy import fft as sfft, ndimage as ndi
from . import droneid, wifi, ble
from .dsp import extract

HERE = os.path.dirname(__file__)
VENDORS = json.load(open(os.path.join(HERE, "drone_vendors.json"), encoding="utf8"))
_OUI = {k.lower(): v for k, v in VENDORS["oui"].items()}


def drone_vendor(fr):
    m = fr.get("tx") or ""
    if m and not fr.get("random_addr") and _OUI.get(m[:8]):
        return _OUI[m[:8]]
    s = fr.get("ssid", "").lower()
    for p, v in VENDORS["ssid_prefix"].items():
        if s.startswith(p.lower()):
            return v + " (network name)"
    return None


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


def cp_test(y, fs, bw, scs=15e3, ratio=72 / 1024):
    """y: burst at fs = 15.36 MS/s / d. Returns rho, control rho, evidence (-log10 p), symbols."""
    L = int(round(fs / scs))
    cp = max(3, int(round(L * ratio)))
    w = max(3, int(round(cp * 0.9)))
    P = np.abs(y) ** 2
    if len(y) < L + cp + w + 4:
        return 0., 0., 0., 0

    def run(L):
        return _fold(y[L:] * np.conj(y[:-L]), (P[L:] + P[:-L]) / 2, L + cp, w)
    rho, k, _ = run(L)
    ctrl = max(run(int(L * f))[0] for f in (0.83, 0.91, 1.09, 1.17) if int(L * f) + cp + w + 4 < len(y)) \
        if len(y) > int(L * .83) + cp + w + 4 else 0.
    dof = max(1.5, k * w / fs * bw)                      # independent samples in the prefix sum
    trials = (L + cp) / max(1, fs / bw)
    ev = -(dof - 1) * np.log10(max(1e-12, 1 - min(rho, .99999) ** 2)) - np.log10(max(trials, 1))
    return rho, ctrl, float(max(ev, 0)), k


def rate_for(bw):
    return 3.84e6 if bw < 2.8e6 else 7.68e6 if bw < 6e6 else 15.36e6 if bw < 13e6 else 30.72e6


def deep_scan(x, fs, p, half_hz):
    """Prefix folding over a whole window: finds steady 15 kHz OFDM far below the noise."""
    out = []
    r, L, T, S = 7.68e6, 512, 548, 3840
    st = p.deep_step_mhz * 1e6
    lim = half_hz - 3e6
    if lim < 0 or len(x) / fs < 5e-3:
        return out
    for f in np.arange(-(lim // st) * st, lim + 1, st):
        y = extract(x, fs, f, 5.6e6, r)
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


def NOISE_GAIN(pct, dof=5.0):
    from scipy.stats import gamma
    return 1.0 / gamma.ppf(pct / 100.0, dof, scale=1 / dof)


# ------------------------------------------------------------------ bursts
def find_bursts(x, fs, p, passband, state=None):
    nf = sfft.next_fast_len(int(round(fs / 58.6e3)))
    nt = len(x) // nf
    if nt < 8:
        return [], None
    win = np.hanning(nf).astype(np.float32)
    S = sfft.fft(x[:nt * nf].reshape(nt, nf) * win, axis=1, workers=2)
    S = (S.real ** 2 + S.imag ** 2).astype(np.float32)
    S = np.fft.fftshift(S, axes=1)
    f = np.fft.fftshift(np.fft.fftfreq(nf, 1 / fs))
    S = S[:, np.abs(f) <= passband]
    f = f[np.abs(f) <= passband]
    raw = S
    S = ndi.uniform_filter(S, (3, 3), mode="nearest")
    # low percentile per frequency, scaled up to the mean noise level (3x3 average of a Hann STFT)
    fl = np.percentile(S[::2], p.noise_pct, axis=0) * NOISE_GAIN(p.noise_pct)
    fl = ndi.median_filter(fl, 9, mode="nearest") + 1e-20
    if state is not None:                      # remember the quietest floor seen, so a busy channel can't hide itself
        m = state.get("fl")
        state["fl"] = fl.copy() if m is None else np.minimum(fl, m * 1.05)
        fl = np.minimum(fl, state["fl"] * 2)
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


def analyse(x, fs, fc, b, p, budget):
    """classify one burst; adds kind, evidence and any decoded frames"""
    g = int(40e-6 * fs)
    i0 = max(0, int(b["t"] * fs) - g)
    i1 = min(len(x), int((b["t"] + b["dur"]) * fs) + g)
    s = x[i0:i1]
    b.update(rho=0., ctrl=0., ev=0., cv=0., kind="other", frames=[])
    piece = int(p.max_burst_us * 1e-6 * fs)
    r = rate_for(b["bw"])
    y = extract(s[:piece], fs, b["f"], min(b["bw"] * 1.12 + 60e3, r * .98), r)
    u, v = refine(y, r)
    y = y[u:v]
    if len(y) < 20:
        return b
    b["us"] = len(y) / r * 1e6 if i1 - i0 <= piece else b["dur"] * 1e6
    m = np.abs(ndi.uniform_filter1d(y, 3))
    k = int(8e-6 * r)
    m = m[k:-k] if len(m) > 4 * k else m
    b["cv"] = float(m.std() / (m.mean() + 1e-12))
    if b["us"] >= p.min_symbols * 1e3 / p.scs_khz * (1 + p.cp_ratio) - 8:
        b["rho"], b["ctrl"], b["ev"], b["nsym"] = cp_test(y, r, b["bw"], p.scs_khz * 1e3, p.cp_ratio)
    if b["rho"] >= p.cp_min_rho and b["rho"] - b["ctrl"] >= p.cp_margin and b["ev"] >= p.cp_min_evidence:
        b["kind"] = "drone_control" if b["bw"] < 3e6 else "drone_video"
        if p.dec_droneid and 7e6 < b["bw"] < 12e6 and 480 < b["us"] < 760:
            a = max(0, i0 - g)
            d, z = droneid.decode(x[a:i1 + g], fs, b["f"], p.turbo_iters, p.zc_min)
            b["zc"] = z
            if z >= max(p.zc_min, 0.4):
                b["kind"] = "drone_id"
            if d:
                b["frames"].append(d)
        return b
    fa = fc + b["f"]
    if p.dec_ble and b["bw"] < 2.4e6 and b["us"] < 500:
        b["frames"] = ble.decode_burst(s, fs, b["f"], fa)
        if b["frames"]:
            b["kind"] = "bluetooth"
            return b
    if b["bw"] > 3.2e6:
        c = b["f"]
        wide = b["bw"] > 11e6
        if wide and 2.40e9 < fa < 2.49e9:              # snap to the Wi-Fi channel grid
            c = 2407e6 + 5e6 * round((fa - 2407e6) / 5e6) - fc
        if wide or b["fill"] > 0.5:
            b["kind"] = "wifi" if wide else "other"
        if p.dec_wifi and budget[0] > 0 and b["us"] > 24 and abs(c) + (8.5e6 if wide else 0) < fs / 2:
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


# ------------------------------------------------------------------ tracker
LABEL = {"drone_control": "Drone control link (15 kHz OFDM hopper)", "drone_video": "Drone video link (15 kHz OFDM)",
         "drone_id": "DJI DroneID broadcast", "drone_weak": "Weak drone video link (below noise)",
         "wifi": "Wi-Fi", "bluetooth": "Bluetooth", "hopper?": "Unknown narrowband hopper", "other": "Unclassified"}


class Tracker:
    """groups bursts into emitters, scores each decision window, applies the M-of-N rule"""

    def __init__(self, p):
        self.p, self.c, self.win, self.ids = p, {}, [], {}
        self.hist = []
        self.m = p.confirm_m

    def _key(self, b):
        if b["kind"] in ("wifi", "bluetooth", "other"):
            return b["kind"]
        if b["kind"] == "hopper?":
            return f"hopper {round(b['bw'] / 4e5)} {round(np.log(max(b['us'], 1)) / .12)}"
        return b["kind"]

    def add(self, b, t0, fc, score=True):
        k = self._key(b)
        c = self.c.setdefault(k, {"kind": b["kind"], "n": 0, "freqs": {}, "snr": [], "rho": [], "ctrl": [], "us": [], "bw": [], "ev": 0.,
                                  "first": t0 + b["t"], "last": 0., "peak": 0., "alarm": False})
        c["n"] += 1
        q = round((fc + b["f"]) / 1e6)
        c["freqs"][q] = c["freqs"].get(q, 0) + 1
        for n in ("snr", "rho", "ctrl", "us", "bw"):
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
        else:
            ven = drone_vendor(f)
            key, cls = (f.get("tx") or "to " + f.get("rx", "?")), "BLE" if f.get("phy", "").startswith("BLE") else "Wi-Fi"
            if rid:
                key, cls = f"RID {rid.get('serial') or f.get('tx')}", rid["type"]
        e = self.ids.setdefault(key, {"class": cls, "n": 0, "first": t, "vendor": ven, "types": {}})
        e["n"] += 1
        e["last"] = t
        e["snr"] = b.get("snr")
        for k, v in f.items():
            if k not in ("t", "remote_id", "frame", "type") and v not in (None, ""):
                e[k] = v
        if rid:
            e.update({k: v for k, v in rid.items() if k != "type" and v is not None})
        ty = f.get("frame") or f.get("message") or "telemetry"
        e["types"][ty] = e["types"].get(ty, 0) + 1

    def close_window(self, t0, t1, bursts, weak):
        """bursts/weak: detections falling in this window. Returns the window record."""
        p = self.p
        by = {}
        for b in bursts:
            if b["kind"].startswith("drone"):
                by.setdefault("drone_ofdm", []).append(min(b["ev"], p.evidence_cap))
        s1 = sum(by.get("drone_ofdm", []))
        n1 = len(by.get("drone_ofdm", []))
        s2 = sum(min(w["ev"], p.evidence_cap) for w in weak)
        n2 = len(weak)
        idhit = any((f.get("type") == "DJI DroneID" or f.get("remote_id")) for b in bursts for f in b["frames"])
        machit = any(drone_vendor(f) for b in bursts for f in b["frames"] if f.get("type") != "DJI DroneID")
        hop = 0
        if p.hopper_alarms:
            g = {}
            for b in bursts:
                if b["kind"] == "hopper?":
                    g.setdefault(self._key(b), []).append(round(b["f"] / 1e6))
            hop = max([len(v) for v in g.values() if len(v) >= p.hop_min_count and len(set(v)) >= p.hop_min_freqs] or [0])
        score, n = s1 + s2, n1 + n2
        hit = (score >= p.alarm_min_score and n >= p.alarm_min_bursts) or hop > 0
        now = (idhit and p.id_alarms) or (machit and p.mac_alarms)
        self.hist.append(hit)
        alarm = bool(now or sum(self.hist[-p.confirm_n:]) >= self.m)
        w = {"t0": t0, "t1": t1, "score": round(score, 1), "n": n, "hit": bool(hit or now), "id": bool(idhit), "mac": bool(machit),
             "alarm": alarm}
        self.win.append(w)
        return w

    def candidates(self):
        p, out = self.p, []
        nwin = max(1, len(self.win))
        for k, c in self.c.items():
            med = lambda n: float(np.median(c[n])) if c[n] else 0.
            kind = c["kind"]
            drone = kind.startswith("drone")
            if kind == "hopper?" and (c["n"] < p.hop_min_count or len(c["freqs"]) < p.hop_min_freqs):
                continue
            alarmed = any(w["alarm"] for w in self.win)
            if drone:
                verdict = "DRONE" if alarmed and (c["ev"] >= p.alarm_min_score or kind == "drone_id") else "possible"
                why = f"matches the DJI-style 15 kHz fingerprint at {med('rho'):.2f} (wrong-timing check {med('ctrl'):.2f})"
                if kind == "drone_weak":
                    why = f"steady 15 kHz pattern {med('rho'):.1f}x background, below the noise"
            elif kind == "hopper?":
                verdict, why = "possible", "repeating hopper that is neither Bluetooth-like nor DJI-like; could be RC, Zigbee or Bluetooth EDR"
            else:
                verdict = "ruled out"
                why = {"wifi": "20 MHz wide Wi-Fi shape, no 15 kHz fingerprint", "bluetooth": "narrow, constant-envelope bursts",
                       "other": "no repeating drone-like structure"}[kind]
            out.append({"key": k, "label": LABEL[kind], "kind": kind, "verdict": verdict, "why": why, "bursts": c["n"],
                        "freqs": sorted(c["freqs"], key=lambda q: -c["freqs"][q])[:8], "nfreq": len(c["freqs"]), "snr": med("snr"), "rho": med("rho"),
                        "ctrl": med("ctrl"), "us": med("us"), "bw": med("bw") / 1e6, "score": round(c["ev"], 1),
                        "per_window": round(c["ev"] / nwin, 1), "first": c["first"], "last": c["last"]})
        for k, e in self.ids.items():
            if e.get("vendor") or e["class"] not in ("Wi-Fi", "BLE"):
                strong = e["class"] not in ("Wi-Fi", "BLE")
                out.append({"key": k, "label": f"{e['class']}: {e.get('model') or e.get('vendor') or e.get('serial') or ''}", "kind": "id",
                            "verdict": "DRONE" if strong and p.id_alarms else "possible", "bursts": e["n"], "freqs": [], "nfreq": 0, "snr": e.get("snr") or 0,
                            "rho": 0, "ctrl": 0, "us": 0, "bw": 0, "score": 0, "per_window": 0, "first": e["first"], "last": e["last"],
                            "why": "decoded identity with valid checksum" if strong else "MAC or network name belongs to a drone maker (weak evidence alone)"})
        o = {"DRONE": 0, "possible": 1, "ruled out": 2}
        return sorted(out, key=lambda q: (o[q["verdict"]], -q["score"], -q["bursts"]))
