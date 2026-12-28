"""IEEE 802.15.4 at 2.4 GHz, the radio format of Zigbee. JR's DMSS remotes use it too, but hop over 1 MHz steps, while Zigbee
stays on its 16 channels at 2405, 2410 ... 2480 MHz. A valid frame away from those channels is therefore a remote."""
import numpy as np
from .dsp import extract

SPS = 4                                               # samples a chip at 8 MS/s
_C0 = np.array([int(v) for v in "11011001110000110101001000101110"])


def _ref(k):
    c = np.roll(_C0, 4 * (k % 8))
    if k >= 8:
        c = c ^ np.tile([0, 1], 16)
    y, p = np.zeros(33 * SPS + SPS, complex), np.sin(np.pi * np.arange(2 * SPS) / (2 * SPS))
    for i, v in enumerate(2 * c - 1):
        y[i * SPS:(i + 2) * SPS] += v * p * (1 if i % 2 == 0 else 1j)
    return y[:32 * SPS]


REF = np.array([_ref(k) for k in range(16)])
_E = np.sqrt((np.abs(REF) ** 2).sum(1))


def crc(p):
    """CRC-16 ITU, lowest bit first, start 0"""
    c = 0
    for v in p:
        c ^= v
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def decode(x, fs, f):
    """a burst starting within the first 200 us of x -> {"payload", "crc_ok", "match"} or None"""
    y = extract(x, fs, f, 3.6e6, 8e6)
    n = 32 * SPS
    if len(y) < 14 * n:
        return None
    # the preamble is the same 16 us symbol eight times: find it and the frequency error
    e = np.convolve(np.abs(y) ** 2, np.ones(16) / 16, "same")
    on = np.flatnonzero(e > np.percentile(e, 90) * .35)
    if not len(on):
        return None
    i0 = max(0, int(on[0]) - n // 2)
    z, best = y[i0:i0 + 5 * n], []
    if len(z) < 4 * n + n - 1:
        return None
    p = np.convolve(np.abs(z) ** 2, np.ones(n), "valid")[:3 * n]
    for c in np.arange(-240e3, 241e3, 24e3):
        w = z * np.exp(-2j * np.pi * c * np.arange(len(z)) / 8e6)
        for s in (0, 1):                              # the spectrum may be mirrored
            q = np.abs(np.correlate(w, np.conj(REF[0]) if s else REF[0], "valid"))[:3 * n] / (np.sqrt(p) * _E[0] + 1e-12)
            q = q[:n] + q[n:2 * n]
            j = int(q.argmax())
            best.append((float(q[j]) / 2, i0 + j, c, s))
    best.sort(reverse=True)
    if best[0][0] < .5:
        return None
    out = None
    for m, i, c, s in best[:6]:                       # a wrong shift can score well on the preamble alone, so read the frame and keep the best
        w = y[i:] * np.exp(-2j * np.pi * c * np.arange(len(y) - i) / 8e6)
        w = np.conj(w) if s else w
        k = len(w) // n
        W = w[:k * n].reshape(k, n)
        v = W[:4] @ np.conj(REF[0])                   # what is left of the frequency error turns the phase from symbol to symbol
        W = W * np.exp(-1j * np.angle((v[1:] * np.conj(v[:-1])).sum()) * np.arange(n) / n)
        Q = np.abs(W @ np.conj(REF).T)
        sym, q = Q.argmax(1), Q.max(1) / (np.sqrt((np.abs(W) ** 2).sum(1)) * _E[0] + 1e-12)
        r = {"payload": b"", "crc_ok": False, "match": float(q[2:12].mean()), "sfd": False}
        a = next((a for a in range(4, min(12, k - 2)) if sym[a] == 7 and sym[a + 1] == 10 and (sym[max(0, a - 4):a] == 0).all()), None)      # start byte A7
        if a is not None:
            b = bytes(int(sym[j] | sym[j + 1] << 4) for j in range(a + 2, k - 1, 2))
            if b:
                t = b[1:1 + (b[0] & 127)]
                r.update(payload=t, sfd=True, match=float(q[a:a + 8].mean()), crc_ok=len(t) > 4 and len(t) == (b[0] & 127) and crc(t[:-2]) == int.from_bytes(t[-2:], "little"))
        if r["crc_ok"]:
            return r
        if out is None or (r["sfd"], r["match"]) > (out["sfd"], out["match"]):
            out = r
    return out


def off_grid(fabs):
    """further than 0.7 MHz from every Zigbee channel"""
    return 2.402e9 < fabs < 2.483e9 and abs((fabs - 2405e6 + 2.5e6) % 5e6 - 2.5e6) > .7e6
