"""Runs a recording through the detector block by block, on several CPU cores when given a pool."""
import time
from collections import deque
from multiprocessing import shared_memory
import numpy as np
from scipy import fft as sfft
from . import detector as D, mobile, oc2, zigbee
from . import ble, droneid, links, native, rc, wifi6
from .params import Params

BLOCK = 0.1       # s
CARRY = 1.2e-3    # s, so a burst cut by a block edge is seen whole next time
KEEP = 30.0       # s of received signal remembered in live mode
COLS, ROWS = 50, 160


BINS = 1024       # frequency steps in the spectrum shown on screen


def spectra(x, fs, half, row=5e-3, most=2500):
    """for the display: [rows, bins] average and peak level in dB, one row per 5 ms, over fc - half to fc + half.
    0 dB is a full-scale tone. Long blocks at high sample rates are thinned out to `most` transforms."""
    n = BINS
    k = len(x) // n
    rows = max(1, int(round(len(x) / fs / row)))
    if k < rows:
        return None
    pick = np.arange(k) if k <= most else np.linspace(0, k - 1, most).astype(int)
    w = np.hanning(n).astype(np.float32)
    P = sfft.fft(x[:k * n].reshape(k, n)[pick] * (w / w.sum()), axis=1)
    P = np.fft.fftshift(P.real ** 2 + P.imag ** 2, axes=1)
    e = np.linspace(0, len(pick), rows + 1).astype(int)
    avg = np.stack([P[a:max(a + 1, b)].mean(0) for a, b in zip(e[:-1], e[1:])])
    top = np.stack([P[a:max(a + 1, b)].max(0) for a, b in zip(e[:-1], e[1:])])
    f = np.abs(np.fft.fftshift(np.fft.fftfreq(n, 1 / fs))) <= half + fs / n
    db = lambda v: (10 * np.log10(v[:, f] + 1e-15)).astype(np.float32)
    return db(avg), db(top)


def picture(raw, skip):
    """spectrogram shrunk to COLS x ROWS, in dB, keeping the peaks"""
    r = raw[skip:]
    e = np.linspace(0, len(r), COLS + 1).astype(int)
    h = np.linspace(0, r.shape[1], ROWS + 1).astype(int)
    m = np.stack([r[a:max(a + 1, z)].max(0) for a, z in zip(e[:-1], e[1:])])
    m = np.stack([m[:, a:max(a + 1, z)].max(1) for a, z in zip(h[:-1], h[1:])], 1)
    return (10 * np.log10(m + 1e-12)).astype(np.float32)


def detect_block(x, nt, last, fs, fc, half, pd, fl, want_image, threads=1):
    """everything that can be done on one block alone. x starts with nt samples repeated from the block before."""
    p = pd if isinstance(pd, Params) else Params(pd)
    T, budget, skip = len(x) / fs, [p.dec_max_per_block, p.rc_max_per_block], nt / fs
    nf = sfft.next_fast_len(int(round(fs / 58.6e3)))
    dt = nf / fs
    hits, img = [], None
    if len(x) < 8 * nf:
        return [], [], None
    if native.lib:
        if fl is None:
            fl = D.noise_floor(x, fs, p, half)
        bs, hits, img = native.process(x, fs, fc, half, nf, p, fl, D.fingerprints(p), skip, want_image, COLS, ROWS, threads, droneid.CHANNELS)
    else:
        bs, im = D.find_bursts(x, fs, p, half, fl)
        if want_image:
            img = picture(im[0], int(skip / dt))
        if p.dec_droneid and p.droneid_search:
            hits += [{"kind": 3, "t": t, "f": f, "rho": z} for t, f, z in droneid.search(x, fs, fc, half, p.droneid_search_min)]
        if p.deep_scan and p.fp_ocusync:
            step = int(0.02 * fs)
            for k in range(nt, len(x) - step + 1, step * 2):    # half the time is enough for a steady signal
                hits += [{"kind": 2, "t": k / fs, "dur": .02, "f": f, "bw": 9e6, "ev": ev, "rho": z, "ctrl": zc} for f, ev, z, zc in D.deep_scan(x[k:k + step], fs, p, half)
                         if z >= p.deep_min_z and z - zc >= 1.5]

    def outside(t, dur):
        """in the repeated part (seen before) or cut off by the end (seen whole next time)"""
        return (nt and t + dur <= skip - 3 * dt) or (not last and t + dur > T - 3 * dt and dur < CARRY * 0.8)
    keep = [D.analyse(x, fs, fc, b, p, budget) for b in sorted(bs, key=lambda b: -b["snr"]) if not outside(b["t"], b["dur"])]
    if p.dec_rc:
        def cut(t, d):
            return x[max(0, int((t - 6e-4) * fs)):int((t + d + 6e-4) * fs)]
        extra = [(t, d, f, 2e5, rc.frsky(cut(t, d), fs, f) or rc.cc2500(cut(t, d), fs, f, d * 1e6, fc + f) or rc.measured(cut(t, d), fs, f, d * 1e6)) for t, d, f in rc.narrow_bursts(x, fs, half) if not outside(t, d)]
        extra += [(t, d, f, 8e5, rc.read_lora(cut(t, min(d, 9e-3)), fs, f, fc + f)) for t, d, f in rc.chains([b for b in keep if b["kind"] in ("bluetooth", "other", "hopper?")])]
        for t, d, f, bw, r in extra:
            if r:
                keep.append(D.as_remote({"t": t, "dur": d, "f": f, "bw": bw, "us": d * 1e6, "snr": 12., "rho": 0., "ctrl": 0., "cv": 0., "frames": [{"type": "RC remote", "frame": r["rc"], **r}]}, p))
        for b in sorted((b for b in keep if b["kind"] in ("bluetooth", "other", "hopper?", "wifi") and 1.2e6 < b["bw"] < 5e6 and 250 < b["us"] < 4600), key=lambda b: -b["snr"])[:p.zigbee_per_block]:
            r = zigbee.decode(x[max(0, int((b["t"] - 1e-4) * fs)):int((b["t"] + b["dur"] + 1e-4) * fs)], fs, b["f"])
            if not r:
                continue
            q, jr = r["payload"], r["payload"][:2] == b"\x41\xcc" and len(r["payload"]) == 59
            if r["crc_ok"] and (jr or zigbee.off_grid(fc + b["f"])):
                b["frames"] = [{"type": "RC remote", "frame": "IEEE 802.15.4", "rc": "JR DMSS" if jr else "802.15.4 remote", "id": q[7:10].hex() if jr else q[3:9].hex(), "check": True}]
                D.as_remote(b, p)
            elif r["sfd"]:
                if r["crc_ok"] and len(q) >= 11 and q[1] & 0x0C and q[3:5] != b"\xff\xff":
                    b["net"] = q[3:5].hex()
                b.update(kind="other", fp=None, zigbee=True)
        def set_flrc(b, r):
            b["frames"] = [{"type": "RC remote", "frame": "FLRC", "id": "" if r["id"] == "aa" * 4 else r["id"],
                            "rc": "FlySky AFHDS 3" if r["id"] == "aa" * 4 else "ExpressLRS F500/F1000" if r["rate"] == 650e3 else "FLRC remote", "check": False, "note": f"SX1280 radio, {r['rate'] / 1e3:.0f} kb/s"}]
            D.as_remote(b, p)
        for b in sorted((b for b in keep if b["kind"] in ("bluetooth", "other", "hopper?") and b["bw"] < 3e6 and 100 < b["us"] < 6000), key=lambda b: -b["snr"])[:p.flrc_per_block]:
            r = links.flrc_exact(x[max(0, int((b["t"] - 5e-5) * fs)):int((b["t"] + min(b["dur"], 5e-4) + 5e-5) * fs)], fs, b["f"], b["bw"], b["us"])
            if r:
                set_flrc(b, r)
        for b in links.flrc(x, fs, fc, [b for b in keep if b["kind"] in ("bluetooth", "other", "hopper?")]):
            b["frames"] = [{"type": "RC remote", "frame": "ExpressLRS F500/F1000", "rc": "ExpressLRS F500/F1000", "id": "", "check": False}]
            D.as_remote(b, p)
        def extra_remote(t, d, f, bw, name, note, **k):
            keep.append({**D.as_remote({"t": t, "dur": d, "f": f, "bw": bw, "us": d * 1e6, "snr": 0., "rho": 0., "ctrl": 0., "cv": 0.,
                                        "frames": [{"type": "RC remote", "frame": name, "rc": name, "id": "", "check": False, "note": note}]}, p), **k})
        if p.lora_scan:
            seen = [b for b in keep if b.get("rc") == "ExpressLRS"]
            for t, d, f, note in links.lora_scan(x, fs, fc, half):
                if not outside(t, d) and not any(abs(b["f"] - f) < 1.2e6 and b["t"] < t + d and t < b["t"] + b["dur"] for b in seen):
                    extra_remote(t, d, f, 8e5, "ExpressLRS", note)
        if p.analog_video:
            for f, std, m in links.analog_video(x, fs, half):
                for l in (keep, hits):                          # a PAL line lasts almost as long as one DJI symbol, so pieces of the picture match
                    l[:] = [b for b in l if not (b.get("fp") and abs(b["f"] - f) < 6e6)]
                extra_remote(T / 2, 4e-3, f, 9e6, f"Analog video ({std})", f"picture lines, match {m:.2f}", kind="drone_analog", ev=p.evidence_cap)
    if p.dec_ble:
        for b in sorted((b for b in keep if b["kind"] in ("bluetooth", "other", "hopper?") and b["bw"] < 2.4e6 and b["dur"] > 7e-4), key=lambda b: -b["snr"])[:p.coded_per_block]:
            fr = ble.decode_coded(x[max(0, int((b["t"] - 1e-4) * fs)):int((b["t"] + min(b["dur"], .02) + 1e-4) * fs)], fs, b["f"], fc + b["f"])
            if fr:
                b.update(kind="bluetooth", frames=fr)
    wide = [b for b in keep if b["bw"] > 5e6 and not b["kind"].startswith("drone")]
    drone = [b for b in keep if b["kind"].startswith("drone")]
    weak = []
    for h in sorted((h for h in hits if h["kind"] == 1), key=lambda h: -h["ev"]):
        if outside(h["t"], h["dur"]) or any(abs(b["f"] - h["f"]) < (b["bw"] + h["bw"]) / 2 + 0.7e6 and b["t"] < h["t"] + h["dur"] and h["t"] < b["t"] + b["dur"] for b in drone):
            continue                                            # the same burst, already found
        if p.wifi_reject and h["fp"] == "ocusync2" and any(abs(b["f"] - h["f"]) < b["bw"] / 2 + 0.4e6 and b["t"] < h["t"] + h["dur"] and h["t"] < b["t"] + b["dur"] for b in wide):
            continue                                            # a slice of a wide Wi-Fi burst; the real link hops on and is heard elsewhere
        if h["fp"] == "ocusync2":                               # the timing alone also fits bits of Wi-Fi and Bluetooth, so its sync sequence must be there
            m, f = oc2.sync(x, fs, h["t"], h["f"])
            if m < oc2.LEAST:
                continue
            h = {**h, "f": f, "sync": m, "ev": max(h["ev"], p.evidence_cap)}
        kind = "drone_wifi" if h["fp"].startswith("wifi") else "drone_control" if h["bw"] < 3e6 else "drone_video"
        b = {**h, "kind": kind, "us": h["dur"] * 1e6, "snr": 10 * np.log10(max(h["rho"], .01) / max(1 - h["rho"], .01)), "cv": 0., "frames": [], "scan": True}
        drone.append(b)
        keep.append(b)
    if p.wifi_reject:
        keep = without_wifi6(x, fs, keep)
    if p.mast_reject:
        without_masts(x, fs, keep)
    have = [b["t"] for b in keep if any(f.get("type") == "DJI DroneID" for f in b["frames"])]
    for h in (h for h in hits if h["kind"] == 3):
        t = h["t"]
        if t < skip - 0.7e-3 or t + 0.7e-3 > T or t < 0 or any(abs(t - q) < 0.4e-3 for q in have):
            continue
        a, e = max(0, int((t - 1.2e-4) * fs)), int((t + 7.8e-4) * fs)
        d, _ = droneid.decode(x[a:e], fs, h["f"], p.turbo_iters, 0.12)
        if d:
            have.append(t)
            keep.append({"t": t, "dur": 6.4e-4, "f": h["f"], "bw": 9e6, "snr": 0., "us": 643., "rho": 0., "ctrl": 0., "ev": p.evidence_cap, "cv": 0., "kind": "drone_id",
                         "fp": "ocusync", "zc": h["rho"], "frames": [d]})
    for h in (h for h in hits if h["kind"] == 2):
        weak.append({**h, "kind": "drone_weak", "fp": None, "us": 2e4, "snr": 0., "frames": []})
    return sorted(keep, key=lambda b: b["t"]), weak, img


def without_masts(x, fs, keep):
    """5G phone masts share O4's 30 kHz OFDM. Relabels only bursts that carry the 5G sync sequence or are the receiver's own overload."""
    c = [b for b in keep if b["kind"].startswith("drone") and str(b.get("fp")).startswith("ocusync")]
    short = sorted((b for b in c if b["fp"] == "ocusync4" and 100 < b["us"] < 1300), key=lambda b: b["us"])[:3]
    for b in c:
        near = abs(b["f"]) < 2.5e6 and b["us"] < 1300 and b["bw"] > 2.5e6
        if near and mobile.overload(x, fs, b["t"], b["dur"]) > .6 or any(b is q for q in short) and mobile.synced(x, fs, b["t"], b["dur"], b["f"]) > mobile.LEAST:
            b.update(kind="other", fp=None, ev=0., mast=True)


def without_wifi6(x, fs, keep):
    """Wi-Fi 6 can have the same symbol timing as DJI's narrow Wi-Fi. Takes such matches out of the drone list."""
    sure, unsure, out = 0, [], []
    q = [b for b in keep if b.get("fp") in ("wifi5", "wifi10") and b["kind"] == "drone_wifi" and not any(D.drone_vendor(f) for f in b["frames"])]
    for b in q:
        a, e = int((b["t"] - 1e-5) * fs), int((b["t"] + min(b["dur"], 3e-4) + 1e-5) * fs)
        g = wifi6.middle_gap(x[max(0, a):e], fs, b["f"], 78125. if b["fp"] == "wifi5" else 156250., b["dur"])
        if wifi6.is_wifi6(g, b["rho"]):
            sure += 1
            out.append(b)
        elif g is None or g > .6 * ((1 - b["rho"]) * 1.2 + .25):
            unsure.append(b)
    if sure > 2 * len(unsure):                                  # the air is full of Wi-Fi 6, so the doubtful ones are too
        out += unsure
    drop = {id(b) for b in out if b.get("scan")}
    for b in out:
        b.update(kind="wifi", fp=None, wifi6=True)
    return [b for b in keep if id(b) not in drop]


def _remote(name, n, *a):
    m = shared_memory.SharedMemory(name=name)
    try:
        x = np.ndarray((n,), np.complex64, m.buf).copy()
    finally:
        m.close()
    return detect_block(x, *a)


class _Now:
    def __init__(self, v):
        self.v = v

    def result(self):
        return self.v


def as_burst(f, fc, dwell):
    """a frame read by another radio of this computer (pcradio.py), in the form of a burst"""
    return {"t": dwell / 2, "dur": 0., "f": f.pop("freq", fc) - fc, "bw": 0., "us": 0., "snr": 0., "rho": 0., "ctrl": 0., "cv": 0., "ev": 0., "side": True,
            "kind": "bluetooth" if str(f.get("phy", "")).startswith("BLE") else "wifi", "frames": [f]}


def run(src, p, start=0.0, stop=None, on_block=None, want_image=False, should_stop=lambda: False, pool=None, workers=1, threads=1):
    """returns summary dict; on_block(info) is called after each block when given. Results don't depend on workers."""
    fs, tr = src.fs, D.Tracker(p)
    a0, a1 = int(start * fs), int((stop or src.duration) * fs)
    W = p.window_ms / 1e3
    live = getattr(src, "live", False)
    if live and p.confirm_m == 1:                     # decide after every snapshot, and hold the alarm over two passes of the plan
        W, tr.hold, tr.pool = src.dwell, 2 * len(src.plan) if p.hold_n else 0, 2 * len(src.plan)
    elif live:                                        # one decision per pass over the channel plan
        W = max(1, round(W / src.dwell / len(src.plan))) * src.dwell * len(src.plan)
    base = tr.hold, tr.pool
    if (a1 - a0) / fs < 1.5 * W * p.confirm_m:        # clip too short for the M-of-N rule
        tr.m = 1
    t_run, S = time.time(), {"done": start, "wi": 0, "pend": [], "weak": []}
    jobs = deque()

    def finish():
        i, n, t0, last, mem, fut, fc, iq, sp, rx = jobs.popleft()
        try:
            keep, weak, img = fut.result()
        finally:
            if mem:
                mem.close()
                mem.unlink()
        if live:
            if any(b["kind"].startswith("drone") or any(f.get("remote_id") or f.get("type") == "DJI DroneID" for f in b["frames"]) for b in keep + weak):
                getattr(src, "notice", lambda f: None)(fc)
            if p.confirm_m == 1:                      # while a channel gets extra snapshots, one pass over the plan takes twice as long
                tr.hold, tr.pool = (v * (2 if getattr(src, "focus", None) else 1) for v in base)
            side = getattr(src, "side", None)
            keep += [as_burst(f, fc, src.dwell) for f in (side.take() if side else [])]
        for l, dst in ((keep, S["pend"]), (weak, S["weak"])):
            for b in l:
                b["at"], b["fabs"] = t0 + b["t"], fc + b["f"]
                if b.get("side"):
                    tr.add_id(b["frames"][0], b["at"], b)
                else:
                    tr.add(b, t0, fc)
                dst.append(b)
        S["done"] = done = (i + n) / fs
        neww = []
        while start + (S["wi"] + 1) * W <= done + 1e-6 or (last and (S["wi"] == 0 or start + S["wi"] * W + W / 2 <= done)):
            w0, w1 = start + S["wi"] * W, start + (S["wi"] + 1) * W
            neww.append(tr.close_window(w0, w1, [b for b in S["pend"] if b["at"] < w1], [b for b in S["weak"] if b["at"] < w1]))
            S["pend"] = [b for b in S["pend"] if b["at"] >= w1]
            S["weak"] = [b for b in S["weak"] if b["at"] >= w1]
            S["wi"] += 1
        if live:
            tr.trim(done - KEEP)
        if on_block:
            on_block({"fc": fc, "t0": i / fs, "t1": done, "image": img, "spectrum": sp, "rx": rx, "bursts": keep, "weak": weak, "iq": iq, "windows": neww, "tracker": tr,
                      "speed": (done - start) / max(1e-6, time.time() - t_run)})

    tail, states, steady = np.zeros(0, np.complex64), {}, not getattr(src, "auto", False)
    try:
        for i, blk in src.blocks(int(BLOCK * fs), a0, a1):
            if should_stop():
                break
            x = np.concatenate([tail, blk])
            x -= x.mean()
            nt, last = len(tail), i + len(blk) >= min(a1, src.n)
            fc = src.fc
            fl = D.noise_floor(x, fs, p, src.half, states.setdefault(fc, {}) if steady else None) if len(x) / fs > 2e-3 else None
            a = (nt, last or live, fs, fc, src.half, dict(p), fl, want_image)
            sp = spectra(x[nt:], fs, src.half) if want_image else None
            rx = {"gain": getattr(src, "gain", None), "clip": getattr(src, "clip", 0.), "extra": getattr(src, "extra", False)}      # as they were for this snapshot
            mem = None
            if pool and workers > 1:
                mem = shared_memory.SharedMemory(create=True, size=x.nbytes)
                np.ndarray(x.shape, np.complex64, mem.buf)[:] = x
                try:
                    fut = pool.submit(_remote, mem.name, len(x), *a)
                except Exception:
                    mem.close()
                    mem.unlink()
                    raise
            else:
                fut = _Now(detect_block(x, *a, threads))
            jobs.append((i, len(blk), (i - nt) / fs, last, mem, fut, fc, x if live else None, sp, rx))
            while jobs and (len(jobs) > workers + 1 or not mem or (jobs[0][5].done() if mem else True)):
                finish()
            if not live:                              # snapshots don't join up, so nothing carries over
                tail = blk[-int(CARRY * fs):].copy()
            if last:
                break
        while jobs and not should_stop():
            finish()
    finally:
        for j in jobs:
            if j[4]:
                try:
                    j[5].result(30)
                except Exception:
                    pass
                j[4].close()
                j[4].unlink()
    return {"windows": tr.win, "candidates": tr.candidates(), "ids": tr.ids, "alarm": any(w["alarm"] for w in tr.win),
            "seconds": S["done"] - start, "took": time.time() - t_run}
