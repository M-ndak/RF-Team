"""Links that the burst finder can't see or name: ExpressLRS below the noise, its FLRC modes, and analog video.

Settings come from the ExpressLRS source code and the PAL and NTSC standards. The LoRa scan also ran on real Jumper T14
recordings (RFUAV), the FLRC marker on a Skydroid H12, T10 and SIYI FT24 (RFUAV), and analog video on one real NTSC drone signal (PySDR)."""
import numpy as np
from scipy import fft as sfft
from . import rc
from .dsp import extract

ELRS0, ELRS_STEP, ELRS_N = 2400.4e6, 1e6, 80                        # ExpressLRS channel grid. Bluetooth sits on whole MHz


def _run(i, n):
    """longest stretch of equal tone numbers (one step either way): (start, length)"""
    d = np.abs(np.diff(i))
    same = np.r_[0, np.minimum(d, n - d) <= 1, 0].astype(np.int8)
    e = np.flatnonzero(np.diff(same))
    if not len(e):
        return 0, 1
    a, b = e[::2], e[1::2]
    k = int(np.argmax(b - a))
    return int(a[k]), int(b[k] - a[k]) + 1


def lora_scan(x, fs, fc, half, spectrum=None):
    """every ExpressLRS channel in view, without needing a burst to stand out. A LoRa preamble is a dozen equal sweeps: multiplied by
    the opposite sweep each becomes the same tone, which gathers the signal's power and finds it about 10 dB deeper than the burst finder.
    Returns [(start s, length s, frequency offset, note)]"""
    out, X = [], spectrum
    need = {5: (9, .38), 6: (8, .28), 7: (7, .22), 8: (6, .2)}       # equal sweeps and share of power in the tone, by spreading factor
    for ch in range(ELRS_N):
        f = ELRS0 + ch * ELRS_STEP - fc
        if abs(f) + rc.BW / 2 > half:
            continue
        if X is None:
            X = sfft.fft(x, sfft.next_fast_len(len(x)))
        y = extract(x, fs, f, rc.BW * .98, rc.BW, X).astype(np.complex64)
        best = None
        for sf, pair in rc._CH.items():
            n = 1 << sf
            k = len(y) // n
            if k < 12:
                continue
            z = y[:k * n].reshape(k, n)
            e = (z.real ** 2 + z.imag ** 2).sum(1) * n + 1e-20
            I, Q = [], []
            for ref in pair:
                P = sfft.fft(z * ref.astype(np.complex64), axis=1)
                P = P.real ** 2 + P.imag ** 2
                i = P.argmax(1)
                r = np.arange(k)
                I.append(i)
                Q.append((P[r, i] + P[r, (i + 1) % n] + P[r, i - 1]) / e)
            for inv in (0, 1):
                a, m = _run(I[inv], n)
                if not need[sf][0] <= m <= 40:
                    continue
                q, b = float(Q[inv][a:a + m].mean()), Q[1 - inv][a + m - 1:a + m + 8]
                if q < need[sf][1] or not len(b) or b.max() < .6 * q:           # two sweeps the other way must follow
                    continue
                if best is None or q > best[0]:
                    best = (q, sf, a * n / rc.BW, m)
        if best:
            q, sf, t, m = best
            out.append((t, (m + 8) * (1 << sf) / rc.BW, f, f"LoRa SF{sf}, {m} equal sweeps, tone share {q:.2f}", q))
    # the skirts of a strong signal also show on the channels beside it: keep the best of neighbours that overlap in time
    out.sort(key=lambda q: -q[4])
    keep = []
    for h in out:
        if not any(abs(h[2] - g[2]) < 1.6e6 and h[0] < g[0] + g[1] and g[0] < h[0] + h[1] for g in keep):
            keep.append(h)
    return [h[:4] for h in keep]


_ALT = 1. - 2. * (np.arange(26) % 2)


def flrc(x, fs, fc, bursts):
    """ExpressLRS F500 and F1000: 388 us packets at 650 kb/s with a 32-bit 1010 preamble, on ExpressLRS's channel grid and a whole number
    of milliseconds apart. No fixed sync word exists (it comes from the pilot's binding phrase), so several packets must agree."""
    c = []
    for b in bursts:
        if not (300 <= b["us"] <= 470 and .35e6 <= b["bw"] <= 1.3e6):
            continue
        a, e = max(0, int((b["t"] - 3e-5) * fs)), int((b["t"] + b["dur"] + 3e-5) * fs)
        y = extract(x[a:e], fs, b["f"], 1.1e6, 5.2e6)
        d = np.convolve(np.angle(y[1:] * np.conj(y[:-1])), np.ones(6) / 6, "same") * 5.2e6 / 2 / np.pi
        best = (0., 0, 0.)
        for o in range(0, min(len(d) - 26 * 8, 560)):
            s = d[o:o + 26 * 8:8]
            m = s.mean()
            v = abs(((s - m) * _ALT).sum()) / (np.abs(s - m).sum() + 1e-9)
            if v > best[0] and 60e3 < np.abs(s - m).mean() < 400e3:
                best = (v, o, m)
        if best[0] < .97:
            continue
        g = (fc + b["f"] + best[2] - ELRS0) / ELRS_STEP
        if abs(g - round(g)) < .15 and -.5 < g < ELRS_N - .5:
            c.append((b["t"] + best[1] / 5.2e6, b))
    out = []
    for t, b in c:                                                  # partners a whole number of ms away, on other channels too
        d = np.array([q[0] - t for q in c if q[1] is not b])
        if len(d) and (np.abs(d * 1e3 - np.round(d * 1e3)) < .035).sum() >= 3:
            out.append(b)
    return out if len({round(b["f"] / 1e6) for b in out}) >= 2 else []


# FLRC, the fast mode of Semtech's SX1280 radio: a 1010 preamble, these 21 fixed bits, then a 32-bit sync word that belongs to one
# transmitter. Read from a SIYI FT24 (325 kb/s) and Skydroid H12 and T10 (1300 kb/s); ExpressLRS F500 and F1000 use 650 kb/s.
FLRC = np.array([int(c) for c in "01010101" "001000011111011100010"], np.uint8)
FLRC_RATES = (1300e3, 650e3, 325e3)


def flrc_exact(x, fs, f, bw, us):
    """one burst with the fixed FLRC bits -> {"rate", "id"} or None"""
    for r in FLRC_RATES:
        if us < 110 * 1e6 / r or not .3 * r < bw < 2.4 * r + 3e5:
            continue
        d = rc.demod(extract(x, fs, f, min(1.5 * r, fs * .9), 8 * r), 8, 6)
        n = len(FLRC)
        for b in rc.find(d[:int(1.2e-4 * 8 * r) + 100 * 8], 8, FLRC, .75, 0, both=True):
            if len(b) >= n + 32:
                return {"rate": r, "id": rc.pack(b[n:n + 32]).hex()}
    return None


LINES = {"PAL": 64e-6, "NTSC": 63.556e-6}


def analog_video(x, fs, half):
    """a steady FM picture signal repeats with every line of the picture. Returns [(frequency offset, standard, match)]"""
    n = int(4e-3 * fs)
    a = max(0, len(x) // 2 - n // 2)
    s = x[a:a + n]
    if len(s) < n:
        return []
    X, out, r = sfft.fft(s, sfft.next_fast_len(len(s))), [], 12e6
    for f in np.arange(-np.floor((half - 4e6) / 2e6), np.floor((half - 4e6) / 2e6) + 1) * 2e6:
        y = extract(s, fs, f, 9e6, r, X)
        e = np.abs(y)
        if e.std() / (e.mean() + 1e-20) > .3:                        # FM has a constant strength; noise measures 0.52
            continue
        d = np.angle(y[1:] * np.conj(y[:-1]))
        d = np.convolve(d - np.median(d), np.ones(8) / 8, "same")
        F = np.abs(sfft.fft(d - d.mean(), 1 << 17)) ** 2
        c = sfft.ifft(F).real
        c = c[:4000] / (c[0] + 1e-20) / (1 - np.arange(4000) / len(d))
        for name, T in LINES.items():
            L = int(round(T * r))
            top = float(c[L - 2:L + 3].max())
            other = float(np.percentile(c[int(L * .25):int(L * .8)], 95))
            again = float(c[2 * L - 4:2 * L + 5].max())
            if top > .45 and top - other > .2 and again > .7 * top and abs(int(np.argmax(c[L - 12:L + 13])) - 12) <= 3:
                out.append((float(f), name, top))
    if not out:
        return []
    b = max(out, key=lambda q: q[2])
    return [b]
