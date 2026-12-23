"""Learn the signal structure of a drone the detector misses.
   python find_fingerprint.py "D:\\Drone Datasets\\file.dat"
Lists burst types and any repeating OFDM symbol structure (put the values in custom_scs_khz and custom_cp_ratio)."""
import sys
import numpy as np
from collections import defaultdict
from dronedet import detector as D, iqio
from dronedet.dsp import extract
from dronedet.params import Params


def fold_scan(bursts, r):
    """try every symbol length and common prefix sizes; median match over the bursts"""
    best = []
    for ratio in (1 / 4, 1 / 8, 0.0703, 1 / 16, 1 / 32):
        for L in range(int(r * 6e-6), int(r * 140e-6)):
            cp = int(round(L * ratio))
            w = int(cp * .9)
            if w < 3:
                continue
            v = []
            for y in bursts:
                if len(y) < 3 * (L + cp):
                    continue
                P = np.abs(y) ** 2
                v.append(D._fold(y[L:] * np.conj(y[:-L]), (P[L:] + P[:-L]) / 2, L + cp, w)[0])
            if len(v) >= max(2, len(bursts) // 2):
                best.append((float(np.median(v)), L / r * 1e6, ratio))
    best.sort(reverse=True)
    keep = []
    for q in best:
        if all(abs(q[1] - k[1]) > 1.5 for k in keep):
            keep.append(q)
        if len(keep) == 3:
            break
    return keep, float(np.median([b[0] for b in best])) if best else 0


def main(sid, seconds=0.5):
    s, p = iqio.Source(sid), Params()
    g = defaultdict(list)
    for i, x in s.blocks(int(.1 * s.fs), 0, int(seconds * s.fs)):
        x = x - x.mean()
        for b in D.find_bursts(x, s.fs, p, s.half)[0]:
            if b["snr"] < 12:
                continue
            r = D.rate_for(b["bw"])
            q = x[int(b["t"] * s.fs):int((b["t"] + min(b["dur"], .003)) * s.fs)]
            y = extract(q, s.fs, b["f"], min(b["bw"] * 1.1, r * .98), r)
            u, v = D.refine(y, r)
            y = y[u:v]
            if len(y) / r > 150e-6:
                g[(r, round(b["bw"] / 1e6 * 2) / 2)].append((y, b))
    print("Trying symbol lengths, please wait...")
    for (r, bw), l in sorted(g.items(), key=lambda q: -len(q[1])):
        if len(l) < 3 or bw < 0.8:
            continue
        l = sorted(l, key=lambda q: -q[1]["snr"])[:8]
        k, base = fold_scan([y[:int(1.2e-3 * r)] for y, _ in l], r)
        print(f"\n{bw} MHz wide bursts, {np.median([b['dur'] for _, b in l]) * 1e6:.0f} us long (background match {base:.2f})")
        for v, us, ra in k:
            print(f"   match {v:.2f}  custom_scs_khz {1e3 / us:.3f}  custom_cp_ratio about {ra:.4f}{'   <-- looks like a fingerprint' if v > .8 and v > base + .35 else ''}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else .5)
