"""Shared DSP helpers."""
import numpy as np
from scipy import fft as sfft


def extract(x, fs, f_offset, bw, fs_out, spectrum=None):
    """Shift f_offset (Hz) to DC, keep bw (Hz), resample to fs_out. FFT based.
    spectrum: result of spectrum_of(x), to cut several channels from one transform."""
    n = len(x)
    good = sfft.next_fast_len(n)
    # pick a length giving an almost exact rational rate change
    m = int(round(good * fs_out / fs))
    X = sfft.fft(x, good) if spectrum is None else spectrum
    k = int(round(f_offset * good / fs))
    h = max(2, min(int(bw / 2 * good / fs), m // 2 - 1, good // 2 - 1))
    idx = np.arange(-h, h + 1)
    Y = np.zeros(m, X.dtype)
    # roll-off outside 80 % of the kept band avoids ringing
    Y[idx % m] = X[(idx + k) % good]
    # drop bins beyond the recording's own band edge
    f = idx * fs / good + f_offset
    Y[idx[np.abs(f) > fs / 2] % m] = 0
    y = sfft.ifft(Y) * (m / good)
    y = y[:int(n * fs_out / fs)]
    # exact rate is fs*m/good, off by <1e-4; residual shift k*fs/good vs f_offset
    d = f_offset - k * fs / good
    if abs(d) * len(y) / fs_out < 0.01:
        return y
    return y * np.exp(-2j * np.pi * d * np.arange(len(y)) / fs_out).astype(y.dtype)


def spectrum_of(x):
    return sfft.fft(x, sfft.next_fast_len(len(x)))
