"""Tells DJI's narrow Wi-Fi (5 or 10 MHz) from Wi-Fi 6, which can use exactly the same symbol length and guard interval.

DJI sends 26 tones, one empty tone, 26 tones, and nothing beside them. Wi-Fi 6 has no empty tone there, or carries on past the edges."""
import numpy as np
from .dsp import extract


def middle_gap(x, fs, f, scs, dur):
    """x: about dur seconds of the signal around offset f. Returns how much power is left where DJI's pattern has none:
    0 = clean gap and quiet neighbours (DJI), 1 = no gap at all. None if it can't tell."""
    n, R = 128, 128 * scs                                            # twice the signal's own width, so the neighbours are visible
    y = extract(x, fs, f, min(R * .98, fs * .98), R)
    L, cp = 128, 32
    T = L + cp
    k = len(y) // T - 1
    if k < 4:
        return None
    # symbol timing and frequency error from the guard interval, using only the middle of the band
    c = y[L:] * np.conj(y[:-L])
    w = np.convolve(c, np.ones(cp - 4), "valid")
    m = min(len(w) // T, k)
    if m < 3:
        return None
    s = w[:m * T].reshape(m, T).sum(0)
    j = int(np.argmax(np.abs(s))) - 2
    cfo = np.angle(s[j + 2]) / (2 * np.pi * L)
    y = y * np.exp(-2j * np.pi * cfo * np.arange(len(y)))
    a = [j + cp // 2 + 2 + i * T for i in range(m + 1)]
    Z = np.array([y[q:q + L] for q in a if q >= 0 and q + L <= len(y)])
    if len(Z) < 3:
        return None
    P = np.fft.fftshift((np.abs(np.fft.fft(Z, axis=1)) ** 2).mean(0))
    best = 9.
    for c0 in range(64 - 34, 64 + 35):                               # the centre is only roughly known (scan steps are 2.5 MHz)
        u = np.r_[P[max(0, c0 - 26):c0], P[c0 + 1:c0 + 27]]
        if len(u) < 52:
            continue
        lo, hi = P[max(0, c0 - 34):max(0, c0 - 28)], P[c0 + 29:c0 + 35]
        if len(lo) < 4 or len(hi) < 4:
            continue
        mu = u.mean() + 1e-20
        # every used tone must be there, too: otherwise any quiet stretch would pass
        full = np.sort(u)[:6].mean() / mu
        v = max(P[c0], lo.mean(), hi.mean()) / mu + max(0., .25 - full) * 2
        best = min(best, float(v))
    return best


def is_wifi6(gap, rho):
    """rho is the match of the guard interval, S/(S+N), so 1-rho is how full the gap should look from noise alone"""
    return gap is not None and gap > (1 - rho) * 1.2 + .25
