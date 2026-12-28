"""Mobile-phone masts that leak into the 2.4 GHz view and look like DJI's O4 link, because 5G uses the same 30 kHz OFDM.

Two exact tests, both measured on a real outdoor recording without a drone (DRFF-R2, outdoor_environment):
  synced()    a 5G mast repeats a published sync sequence (PSS, 3GPP TS 38.211, 7.4.2.2) every 20 ms. Drones don't send it.
  overload()  a strong signal can overload the receiver, and a copy of its squared envelope appears around the tuned frequency.
              The OFDM timing survives in it, but such a copy is real-valued, which a transmitted signal never is."""
import numpy as np
from scipy import fft as sfft
from .dsp import extract

R, N = 7.68e6, 256                                    # one 30 kHz symbol = 256 samples


def _pss(k):
    x = [0, 1, 1, 0, 1, 1, 1]
    while len(x) < 127:
        x.append((x[-3] + x[-7]) % 2)
    F = np.zeros(N, complex)
    F[(np.arange(127) - 63) % N] = [1 - 2 * x[(n + 43 * k) % 127] for n in range(127)]
    s = sfft.ifft(F)
    return s / np.sqrt((np.abs(s) ** 2).sum())


PSS = [_pss(k) for k in range(3)]
LEAST = .27                                           # a mast gives .38-.48 at its strongest, drones and noise up to .15


def synced(x, fs, t, dur, f):
    """best match (0-1) with the 5G sync sequence inside a burst"""
    y = extract(x[max(0, int((t - 5e-5) * fs)):int((t + min(dur, 1.2e-3) + 5e-5) * fs)], fs, f, 7e6, R)
    if len(y) < 2 * N:
        return 0.
    n = sfft.next_fast_len(len(y) + N)
    Y, S = sfft.fft(y, n), np.array([np.conj(sfft.fft(s, n)) for s in PSS])
    b = np.abs(sfft.fftfreq(n, 1 / R)) < 2.1e6
    step, best = max(1, round(7.5e3 / (R / n))), 0.
    for c in range(-int(9e5 / (R / n)), int(9e5 / (R / n)) + 1, step):
        Z = np.roll(Y, -c) * b
        z = np.abs(sfft.ifft(np.vstack([Z[None], Z * S]))) ** 2
        p = np.cumsum(np.r_[0, z[0]])
        p = p[N:len(y)] - p[:len(y) - N]
        best = max(best, float((z[1:, :len(p)].max(0) / (p + .1 * p.max() + 1e-20)).max()))
    return best


def overload(x, fs, t, dur):
    """0-1: how real-valued the signal around the tuned frequency is during a burst"""
    y = extract(x[max(0, int(t * fs)):int((t + dur) * fs)], fs, 0., 5e6, R)
    y = y - y.mean() if len(y) else y
    return float(np.abs((y * y).sum()) / ((np.abs(y) ** 2).sum() + 1e-20))
