"""Runs a recording through the detector block by block."""
import time
import numpy as np
from . import detector as D

BLOCK = 0.1       # s
CARRY = 1.2e-3    # s, so a burst cut by a block edge is seen whole next time


def run(src, p, start=0.0, stop=None, on_block=None, want_image=False, should_stop=lambda: False):
    """returns summary dict; on_block(info) is called after each block when given"""
    fs, tr = src.fs, D.Tracker(p)
    a0, a1 = int(start * fs), int((stop or src.duration) * fs)
    tail = np.zeros(0, np.complex64)
    W = p.window_ms / 1e3
    if (a1 - a0) / fs < 1.5 * W * p.confirm_m:        # clip too short for the M-of-N rule
        tr.m = 1
    pend, weak, wi, t_run = [], [], 0, time.time()
    done, state = start, {}
    for i, blk in src.blocks(int(BLOCK * fs), a0, a1):
        if should_stop():
            break
        x = np.concatenate([tail, blk])
        t0 = (i - len(tail)) / fs
        x = x - x.mean()
        nt = len(tail)
        bs, im = D.find_bursts(x, fs, p, src.half, state)
        T = len(x) / fs
        budget = [p.dec_max_per_block]
        keep = []
        last = i + len(blk) >= min(a1, src.n)
        for b in bs:
            e = b["t"] + b["dur"]
            if nt and e <= nt / fs - 3 * im[2]:
                continue                                    # already handled in the previous block
            if not last and e > T - 3 * im[2] and b["dur"] < CARRY * 0.8:
                continue                                    # cut off: wait for the next block
            D.analyse(x, fs, src.fc, b, p, budget)
            keep.append(b)
            tr.add(b, t0, src.fc)
            b["at"] = t0 + b["t"]
            pend.append(b)
        if p.deep_scan and p.scs_khz == 15:
            step = int(0.02 * fs)
            for k in range(nt, len(x) - step + 1, step * 2):   # half the time is enough for a steady signal
                for f, ev, z, zc in D.deep_scan(x[k:k + step], fs, p, src.half):
                    if z >= p.deep_min_z and z - zc >= 2.0:
                        w = {"kind": "drone_weak", "t": k / fs, "at": t0 + k / fs, "dur": .02, "f": f, "bw": 9e6, "ev": ev, "snr": 0., "rho": z,
                             "ctrl": zc, "us": 2e4, "frames": []}
                        weak.append(w)
                        tr.add(w, t0, src.fc)
        done = (i + len(blk)) / fs
        neww = []
        while start + (wi + 1) * W <= done + 1e-6 or (last and (wi == 0 or start + wi * W + W / 2 <= done)):
            w0, w1 = start + wi * W, start + (wi + 1) * W
            neww.append(tr.close_window(w0, w1, [b for b in pend if w0 <= b["at"] < w1], [b for b in weak if w0 <= b["at"] < w1]))
            pend = [b for b in pend if b["at"] >= w1]
            weak = [b for b in weak if b["at"] >= w1]
            wi += 1
        if on_block:
            on_block({"t0": i / fs, "t1": done, "image": im if want_image else None, "offset": nt / fs, "bursts": keep, "windows": neww,
                      "tracker": tr, "speed": (done - start) / max(1e-6, time.time() - t_run)})
        tail = blk[-int(CARRY * fs):]
        if last:
            break
    return {"windows": tr.win, "candidates": tr.candidates(), "ids": tr.ids, "alarm": any(w["alarm"] for w in tr.win),
            "seconds": done - start, "took": time.time() - t_run}
