"""DJI DroneID (OcuSync 2/3, unencrypted) decoder: IQ -> CRC-checked payload.

Written from the public protocol descriptions (Schiller et al., NDSS 2023, and the
proto17/dji_droneid notes, MIT) and 3GPP TS 36.212. Newer O4 drones encrypt this
payload; they can be detected here but not read.
"""
import re
import struct
from datetime import datetime, timezone
import numpy as np
from functools import lru_cache
from .dsp import extract, spectrum_of

FS = 15.36e6
N = 1024
CPS = [80, 72, 72, 72, 72, 72, 72, 72, 80]
BINS = np.r_[np.arange(-300, 0), np.arange(1, 301)]
K = 1408

DEVICE_TYPES = {1: "Inspire 1", 4: "Phantom 3 Std", 11: "Phantom 4", 16: "Mavic Pro", 17: "Inspire 2",
    18: "Phantom 4 Pro", 21: "Spark", 23: "M600 Pro", 24: "Mavic Air", 25: "M200", 26: "Phantom 4 Series",
    27: "Phantom 4 Adv", 28: "M210", 30: "M210 RTK", 35: "Phantom 4 RTK", 36: "Phantom 4 Pro V2",
    41: "Mavic 2", 44: "M200 V2", 51: "Mavic 2 Enterprise", 53: "Mavic Mini", 58: "Mavic Air 2",
    59: "P4 Multispectral", 60: "M300 RTK", 61: "DJI FPV", 63: "Mini 2", 66: "Air 2S", 67: "M30",
    68: "Mavic 3", 69: "Mavic 2 Enterprise Advanced", 70: "Mini SE", 87: "Mini 3"}


@lru_cache(None)
def zc_freq(root):
    n = np.arange(601)
    z = np.exp(-1j * np.pi * root * n * (n + 1) / 601)
    return np.delete(z, 300)


@lru_cache(None)
def zc_time(root):
    X = np.zeros(N, complex)
    X[BINS % N] = zc_freq(root)
    return np.fft.ifft(X) * N / np.sqrt(600)


@lru_cache(None)
def gold(length=7200, x2init=0x12345678):
    nc = 1600
    x1 = np.zeros(length + nc + 31, np.uint8)
    x2 = np.zeros_like(x1)
    x1[0] = 1
    x2[:31] = [(x2init >> i) & 1 for i in range(31)]
    for i in range(length + nc):
        x1[i + 31] = x1[i + 3] ^ x1[i]
        x2[i + 31] = x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i]
    return x1[nc:nc + length] ^ x2[nc:nc + length]


# ---------------------------------------------------------------- turbo code
_PERM = [0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
         1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31]


@lru_cache(None)
def _rate_map(D=K + 4):
    """index into [d0|d1|d2] for each circular-buffer position, -1 = dummy"""
    R = -(-D // 32)
    kp = R * 32
    nd = kp - D
    y = np.r_[-np.ones(nd, int), np.arange(D)]
    v0 = y.reshape(R, 32)[:, _PERM].T.ravel()
    k = np.arange(kp)
    pi = (np.array(_PERM)[k // R] + 32 * (k % R) + 1) % kp
    v2 = y[pi]
    w = np.empty(3 * kp, int)
    w[:kp] = v0
    w[kp::2] = np.where(v0 >= 0, v0 + D, -1)
    w[kp + 1::2] = np.where(v2 >= 0, v2 + 2 * D, -1)
    w = np.roll(w, -2 * R)              # rv 0
    return w[w >= 0]


def _derate(llr):
    m = _rate_map()
    idx = np.resize(m, len(llr))
    d = np.zeros(3 * (K + 4))
    np.add.at(d, idx, llr)
    return d.reshape(3, K + 4)


def _trellis():
    nxt = np.zeros((8, 2), int)
    par = np.zeros((8, 2), int)
    for s in range(8):
        a, b, c = (s >> 2) & 1, (s >> 1) & 1, s & 1     # D1 D2 D3
        for u in (0, 1):
            f = u ^ b ^ c                                # 1 + D2 + D3
            par[s, u] = f ^ a ^ c                        # 1 + D + D3
            nxt[s, u] = (f << 2) | (a << 1) | b
    return nxt, par


_NXT, _PAR = _trellis()
_PREV = [[(s, u) for s in range(8) for u in (0, 1) if _NXT[s, u] == t] for t in range(8)]
_PS = np.array([[p[0] for p in q] for q in _PREV])
_PU = np.array([[p[1] for p in q] for q in _PREV])


def _siso(ls, lp, la, ts, tp):
    """max-log-MAP. LLR > 0 means bit 1."""
    n = len(ls)
    sy = np.r_[ls + la, ts]
    pa = np.r_[lp, tp]
    # gamma[k, s, u]
    g = 0.5 * (sy[:, None, None] * np.array([-1, 1.])[None, None, :] + pa[:, None, None] * (2 * _PAR - 1)[None])
    T = n + 3
    al = np.full((T + 1, 8), -1e9)
    al[0, 0] = 0
    for k in range(T):
        m = al[k][_PS] + g[k][_PS, _PU]
        a = m.max(1)
        al[k + 1] = a - a.max()
    be = np.full(8, -1e9)
    be[0] = 0
    out = np.empty(n)
    for k in range(T - 1, -1, -1):
        m = be[_NXT] + g[k]
        if k < n:
            f = al[k][:, None] + m
            out[k] = f[:, 1].max() - f[:, 0].max()
        be = m.max(1)
        be = be - be.max()
    return out - ls - la


def _crc24a(b):
    c = 0
    for x in b:
        c ^= x << 16
        for _ in range(8):
            c = ((c << 1) ^ 0x1864CFB if c & 0x800000 else c << 1) & 0xFFFFFF
    return c


def turbo_decode(llr, iters=6):
    d = _derate(llr)
    d = d / (np.abs(d).mean() + 1e-9) * 2
    s, p1, p2 = d[0, :K], d[1, :K], d[2, :K]
    t = d[:, K:]
    # 36.212 5.1.3.2.2 tail multiplexing
    ts1 = np.array([t[0, 0], t[2, 0], t[1, 1]])
    tp1 = np.array([t[1, 0], t[0, 1], t[2, 1]])
    ts2 = np.array([t[0, 2], t[2, 2], t[1, 3]])
    tp2 = np.array([t[1, 2], t[0, 3], t[2, 3]])
    i = np.arange(K, dtype=np.int64)
    pi = (43 * i + 88 * i * i) % K
    la = np.zeros(K)
    for _ in range(iters):
        e1 = 0.75 * _siso(s, p1, la, ts1, tp1)
        e2 = 0.75 * _siso(s[pi], p2, e1[pi], ts2, tp2)
        la = np.empty(K)
        la[pi] = e2
        by = np.packbits((s + e1 + la) > 0).tobytes()
        if _crc24a(by) == 0 and any(by):
            return by
    return None


def _crc16(b):                      # reflected 0x1021, init 0x3692
    c = 0x3692
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


STATE = ((0x01, "serial valid"), (0x04, "home point set"), (0x10, "motors on"), (0x20, "in the air"), (0x40, "GPS valid"), (0x80, "altitude valid"),
         (0x100, "height valid"), (0x200, "horizontal speed valid"), (0x400, "vertical speed valid"))


def motion(vn, ve, vu, yaw):
    """speeds in cm/s and yaw in 1/100 degree -> m/s, course over ground and heading in degrees from north"""
    g = float(np.hypot(vn, ve)) / 100
    return {"v_north": vn / 100, "v_east": ve / 100, "v_up": vu / 100, "speed_ms": round(g, 2),
            "course": round(float(np.degrees(np.arctan2(ve, vn))) % 360, 1) if g >= 0.3 else None,      # no direction of travel while hovering
            "heading": round(yaw / 100 % 360, 1)}


def place(lat, lon, names):
    """degrees from DJI's radians * 1e7. Both zero means the drone doesn't know (no GPS fix)"""
    if lat == 0 and lon == 0:
        return {}
    a, o = round(lat / 174533.0, 6), round(lon / 174533.0, 6)
    return dict(zip(names, (a, o))) if abs(a) <= 90 and abs(o) <= 180 else {}


def text(b):
    return re.sub(r"[^\x20-\x7e]", "", b.split(b"\0")[0].decode("latin1"))


def telemetry(version, d):
    """the fields after the version byte. Shared by the OcuSync broadcast and DJI's Wi-Fi beacon element"""
    out = {}
    if version == 1 and len(d) >= 54:                    # older Wi-Fi drones: pitch and roll, but no pilot position
        v = struct.unpack("<HH16siihhhhhhhhii", d[:52])
        lat, lon, alt, hgt, vel, yaw = v[4], v[3], v[5], v[6], v[7:10], v[12]
        out.update(place(v[14], v[13], ("home_lat", "home_lon")), pitch=v[10] / 100, roll=v[11] / 100)
        kind = d[52]
    elif len(d) >= 65:
        v = struct.unpack("<HH16siihhhhhhQiiiiB", d[:65])
        lat, lon, alt, hgt, vel, yaw = v[4], v[3], v[5], v[6], v[7:10], v[10]
        out.update(place(v[12], v[13], ("pilot_lat", "pilot_lon")), **place(v[15], v[14], ("home_lat", "home_lon")))
        if 1.4e12 < v[11] < 4e12:
            out["gps_time"] = datetime.fromtimestamp(v[11] / 1000, timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
        kind = v[16]
    else:
        return None
    out.update(place(lat, lon, ("lat", "lon")), **motion(*vel, yaw))
    out.update(sequence=v[0], serial=text(v[2]), model=DEVICE_TYPES.get(kind, f"type {kind}"), altitude_m=float(alt), height_m=hgt / 10,     # whole metres, and tenths of a metre
              
               state=", ".join(n for b, n in STATE if v[1] & b), version=version)
    if "lat" not in out:
        out["note"] = "the drone has no GPS position yet"
    return out


def parse(by):
    """176 bytes that passed the 24-bit checksum. Byte 0 is the message length, and a second checksum follows the message."""
    n = by[0] + 1
    ok = 10 <= n <= len(by) - 5 and _crc16(by[:n]) == int.from_bytes(by[n:n + 2], "little")
    r = {"type": "DJI DroneID", "crc_ok": True, "inner_crc_ok": ok}
    if by[2:6] in (b"INFP", b"CRYP"):                    # O4 packets name themselves, and 4 open bytes identify the session
        return {**r, "encrypted": True, "session": by[6:10].hex(), "message": "encrypted", "note": "O4 DroneID: contents are encrypted. Only the session code is readable"}
    if by[1] == 0x10 and ok:
        t = telemetry(by[2], by[3:])
        if t:
            return {**r, **t}
    if by[1] == 0x10:                                    # don't show scrambled bytes as a serial number or position
        return {**r, "encrypted": True, "message": "encrypted", "note": "DroneID from a DJI drone, but its contents are encrypted or in an unknown layout"}
    return {**r, "message": f"0x{by[1]:02x}", "note": "valid DroneID frame that carries no telemetry"}


# ---------------------------------------------------------------- burst demod
def zc_score(y):
    """normalised correlation with ZC root 600. y at 15.36 MS/s."""
    z = zc_time(600)
    if len(y) < N + 10:
        return 0.0, 0
    n = len(y)
    m = 1 << int(np.ceil(np.log2(n + N)))
    c = np.fft.ifft(np.fft.fft(y, m) * np.conj(np.fft.fft(z, m)))[:n - N + 1]
    e = np.r_[0, np.cumsum(np.abs(y) ** 2)]
    r = np.abs(c) / np.sqrt((e[N:] - e[:-N]) * np.sum(np.abs(z) ** 2) + 1e-12)
    i = int(np.argmax(r))
    return float(r[i]), i


CHANNELS = [2399.5e6, 2414.5e6, 2429.5e6, 2444.5e6, 2459.5e6, 2474.5e6, 5741.5e6, 5756.5e6, 5776.5e6, 5796.5e6, 5816.5e6, 5831.5e6]


@lru_cache(None)
def _zc_half(root):
    X = np.zeros(512, np.complex64)
    k = BINS[np.abs(BINS) <= 230]
    X[k % 512] = zc_freq(root)[np.abs(BINS) <= 230]
    t = np.fft.ifft(X)
    return (t / np.sqrt(np.sum(np.abs(t) ** 2))).astype(np.complex64)


def search(x, fs, fc, half, min_match=0.2, spectrum=None):
    """matched filter for both sync symbols on every known channel in view.
    Returns [(burst start s, channel offset Hz, match)]"""
    from scipy import fft as sfft
    out, r = [], 7.68e6
    X = None
    for ch in CHANNELS:
        f = ch - fc
        if abs(f) + 4.6e6 > half:
            continue
        X = spectrum if spectrum is not None else spectrum_of(x) if X is None else X
        y = extract(x, fs, f, 6.9e6, r, X).astype(np.complex64)
        if len(y) < 5000:
            continue
        m = sfft.next_fast_len(len(y) + 512)
        F = sfft.fft(y, m)
        e = np.r_[0, np.cumsum(np.abs(y).astype(np.float64) ** 2)]
        e = np.sqrt(np.maximum(e[512:] - e[:-512], 1e-20 + e[-1] / len(y) * 512 * 1e-3))
        c = [np.abs(sfft.ifft(F * np.conj(sfft.fft(_zc_half(q), m)))[:len(e)]) / e for q in (600, 147)]
        d = 2 * (512 + 36)
        # carrier error shifts the two peaks slightly differently: allow a few samples
        from scipy.ndimage import maximum_filter1d
        j = np.minimum(c[0][:-d], maximum_filter1d(c[1], 9)[d:])
        for _ in range(6):
            i = int(np.argmax(j))
            if j[i] < min_match:
                break
            out.append((i / r - 3 * 71.4e-6, f, float(j[i])))
            j[max(0, i - 6000):i + 6000] = 0
    return out


def decode(x, fs, f_offset, iters=6, min_zc=0.25):
    """x: IQ around one burst (with a little margin). Returns (result|None, zc_score)."""
    y = extract(x, fs, f_offset, 10.4e6, FS).astype(np.complex128)
    # fractional CFO from cyclic prefixes
    p = y[N:] * np.conj(y[:-N])
    best = (0.0, 0, 0, 0.0)
    base = np.angle(p.sum()) / 2 / np.pi * FS / N
    t = np.arange(len(y)) / FS
    y0 = y * np.exp(-2j * np.pi * base * t)
    for b in range(-20, 21):                         # whole-carrier error from the coarse centre estimate
        yb = y0 * np.exp(-2j * np.pi * b * 15e3 * t)
        r, i = zc_score(yb)
        # A ZC sequence trades carrier error for delay, so one ZC alone is ambiguous.
        # The second one (root 147, two symbols later) trades differently: require both.
        seg = yb[i + 2 * (72 + N):i + 2 * (72 + N) + N]
        r2 = 0.0
        if len(seg) == N:
            r2 = np.abs(np.vdot(zc_time(147), seg)) / np.sqrt(np.sum(np.abs(seg) ** 2) * N * 1.0 + 1e-12) \
                * np.sqrt(N / np.sum(np.abs(zc_time(147)) ** 2))
        if r * r2 > best[0]:
            best = (r * r2, i, b, r)
    if best[0] == 0:
        return None, 0.0
    _, i4, b, r = best
    if r < min_zc:
        return None, r
    y = y0 * np.exp(-2j * np.pi * b * 15e3 * t)
    start = i4 - (sum(CPS[:4]) + 3 * N)              # start of symbol 1's cyclic prefix
    # exact fractional CFO, now that the prefix positions are known
    acc, pos = 0j, start
    for c in CPS:
        u = y[max(pos, 0) + 6:max(pos, 0) + c - 6]
        w = y[max(pos, 0) + 6 + N:max(pos, 0) + c - 6 + N]
        m = min(len(u), len(w))
        if pos >= 0 and m > 20:
            acc += np.vdot(u[:m], w[:m])
        pos += c + N
    y = y * np.exp(-1j * np.angle(acc) / N * np.arange(len(y)))
    F, pos = [], start
    y = np.r_[np.zeros(4000), y, np.zeros(4000)]
    for c in CPS:
        a = 4000 + pos + c - 8                       # sample a little early, inside the prefix
        seg = y[max(a, 0):max(a, 0) + N]
        if len(seg) < N or a < 0:
            return None, r
        F.append(np.fft.fft(seg)[BINS % N])
        pos += c + N
    h1, h2 = F[3] / zc_freq(600), F[5] / zc_freq(147)
    sm = lambda h: np.convolve(np.pad(h * np.exp(2j * np.pi * BINS * 8 / N), 4, "edge"), np.ones(9) / 9, "valid")
    h1, h2 = sm(h1), sm(h2)
    dphi = np.angle(np.vdot(h1, h2)) / 2             # residual phase per symbol
    h = (h1 * np.exp(1j * dphi) + h2 * np.exp(-1j * dphi)) / 2
    syms = []
    for k in (1, 2, 4, 6, 7, 8):
        syms.append(F[k] * np.exp(2j * np.pi * BINS * 8 / N) * np.conj(h * np.exp(1j * dphi * (k - 4))))
    s = np.concatenate(syms)
    s = s / (np.sqrt(np.mean(np.abs(s) ** 2)) + 1e-12)
    g = 1.0 - 2.0 * gold()
    for rot in range(4):
        q = s * 1j ** rot
        llr = np.empty(7200)
        llr[0::2], llr[1::2] = -q.real, -q.imag
        by = turbo_decode(np.clip(llr, -3, 3) * g, 1 if rot == 0 and iters == 1 else iters)
        if by:
            return parse(by), r
    return None, r
