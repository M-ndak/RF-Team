"""Exact check for DJI's OcuSync 2 control link (Mavic 2).

Every burst has 7 symbols of 133 samples at 1.92 MS/s: 128 plus a prefix of 5, on 72 carriers 15 kHz apart. Symbols 2 and 7
are the same fixed Zadoff-Chu sequence, length 73, root 50, with the centre one left out. Measured in DroneDetect: real bursts
match it at 0.85-0.96, look-alikes (pieces of Wi-Fi and Bluetooth) at 0.31 or less."""
import functools
import numpy as np
from scipy import fft as sfft
from .dsp import extract

RATE, SYM, GAP, N = 1.92e6, 133, 665, 4096
LEAST = 0.45
_n = np.r_[0:36, 37:73]


def symbol(root=50):
    S = np.zeros(128, complex)
    S[(_n - 36) % 128] = np.exp(-1j * np.pi * root * _n * (_n + 1) / 73)
    t = np.fft.ifft(S) * 128 / np.sqrt(72)
    return np.r_[t[-5:], t]


@functools.lru_cache(1)
def _bank():
    """the symbol at every frequency error up to 600 kHz, in half-carrier steps"""
    c = np.arange(-40, 40.1, .5)
    s = symbol()
    return c, np.conj(np.fft.fft(s * np.exp(2j * np.pi * c[:, None] * np.arange(SYM) / 128), N, axis=1)).astype(np.complex64), float((np.abs(s) ** 2).sum())


def sync(x, fs, t, f):
    """how well a burst at time t and offset f matches the pair of sync symbols: (match 0 to 1, offset of the link in Hz)"""
    a, b = max(0, int((t - 7e-4) * fs)), int((t + 1.3e-3) * fs)
    y = extract(x[a:b], fs, f, 1.9e6, RATE)[:N - SYM]
    if len(y) < GAP + SYM + 1:
        return 0., f
    c, B, E = _bank()
    k = len(y) - SYM + 1
    e = np.r_[0, np.cumsum(np.abs(y) ** 2)]
    w = (e[SYM:] - e[:-SYM])[:k]
    r = sfft.ifft(sfft.fft(y.astype(np.complex64), N) * B, axis=1)[:, :k]
    z = (r.real ** 2 + r.imag ** 2) / ((w + 1e-3 * w.max() + 1e-20) * E)
    z = z[:, :-GAP] + z[:, GAP:]
    i = int(z.argmax()) // z.shape[1]
    return float(np.sqrt(z[i].max() / 2)), f + c[i] * 15e3
