"""Bluetooth LE 1M advertising packets (channels 37/38/39) with CRC check."""
import numpy as np
from .dsp import extract
from . import remoteid

ADV = {2402e6: 37, 2426e6: 38, 2480e6: 39}
_AA = np.array([(0x8E89BED6 >> i) & 1 for i in range(32)])
_PDU = ["ADV_IND", "ADV_DIRECT", "ADV_NONCONN", "SCAN_REQ", "SCAN_RSP", "CONNECT", "ADV_SCAN", "ADV_EXT"]


def _white(ch, n):
    r = [1] + [(ch >> (5 - i)) & 1 for i in range(6)]
    o = np.empty(n, np.uint8)
    for i in range(n):
        b = r[6]
        o[i] = b
        r = [b] + r[:6]
        r[4] ^= b
    return o


def _crc(bits):
    c = 0x555555
    # LFSR, LSB-first transmission
    r = [(c >> i) & 1 for i in range(24)]
    for x in bits:
        f = r[23] ^ int(x)
        r = [f] + r[:23]
        for t in (1, 3, 4, 6, 9, 10):
            r[t] ^= f
    return r[::-1]


def printable(s):
    return "".join(c for c in s if c.isprintable())


def _name(ad):
    """the device name, such as DJI-AIR3S-1A2B"""
    i = 0
    while i + 1 < len(ad) and ad[i]:
        if ad[i + 1] in (8, 9):
            return printable(ad[i + 2:i + 1 + ad[i]].decode("utf8", "replace"))
        i += 1 + ad[i]
    return ""


def decode_burst(x, fs, f_offset, fc_abs):
    ch = next((c for f, c in ADV.items() if abs(f - fc_abs) < 0.7e6), None)
    if ch is None:
        return []
    f0 = next(f for f, c in ADV.items() if c == ch)
    y = extract(x, fs, f_offset + (f0 - fc_abs), 1.6e6, 8e6)
    d = np.angle(y[1:] * np.conj(y[:-1]))
    d = np.convolve(d, np.ones(8) / 8, "same")
    out = []
    for o in range(8):
        s = d[o::8]
        if len(s) < 90:
            return []
        s = s - np.median(s)
        cc = np.convolve(np.sign(s), (2 * _AA - 1)[::-1], "valid")
        for h in np.flatnonzero(cc >= 30):
            ref = s[h:h + 32]
            off = (ref[_AA == 1].mean() + ref[_AA == 0].mean()) / 2
            b = (s[h + 32:h + 32 + 8 * 42] > off).astype(np.uint8)
            b = b ^ _white(ch, len(b))
            if len(b) < 40:
                continue
            by = np.packbits(b[:len(b) // 8 * 8], bitorder="little").tobytes()
            n = by[1] & 0x3F
            if n < 6 or n > 37 or len(b) < 16 + 8 * n + 24:
                continue
            if _crc(b[:16 + 8 * n]) != [int(v) for v in b[16 + 8 * n:40 + 8 * n]]:
                continue
            p = by[2:2 + n]
            r = {"frame": "BLE " + _PDU[by[0] & 7] if (by[0] & 15) < 8 else "BLE", "tx": ":".join(f"{v:02x}" for v in p[5::-1]),
                 "phy": f"BLE ch{ch}", "random_addr": bool(by[0] & 0x40), "t": h / 1e6}
            name = _name(p[6:])
            if name:
                r["model"] = name
            rid = remoteid.from_ble_ad(p[6:])
            if rid:
                r["remote_id"] = rid
            return [r]
    return out


# ------------------------------------------------------------------ Bluetooth 5 Long Range (coded PHY)
def _conv(b):
    """rate 1/2 code of the Bluetooth core specification, K = 4"""
    s, o = [0, 0, 0], []
    for v in b:
        v = int(v)
        o += [v ^ s[0] ^ s[1] ^ s[2], v ^ s[1] ^ s[2]]
        s = [v] + s[:2]
    return np.array(o, np.uint8)


def _spread(c):
    """each coded bit becomes four: 0 -> 0011, 1 -> 1100"""
    return np.array([[0, 0, 1, 1], [1, 1, 0, 0]], np.uint8)[c].ravel()


_PRE = np.r_[np.tile([0, 0, 1, 1, 1, 1, 0, 0], 10).astype(np.uint8), _spread(_conv(_AA))]
_NX = np.array([[(u << 2) | (s >> 1) for u in (0, 1)] for s in range(8)])                  # state = last three bits, newest on top
_OUT = np.array([[[u ^ (s >> 2) ^ ((s >> 1) & 1) ^ (s & 1), u ^ ((s >> 1) & 1) ^ (s & 1)] for u in (0, 1)] for s in range(8)])


def _viterbi(soft, start):
    """soft > 0 means 1. Returns the bits; the path begins in a known state"""
    n = len(soft) // 2
    m = np.full(8, -1e9)
    m[start] = 0
    back = np.empty((n, 8), np.int64)
    o = 2. * _OUT - 1
    prev = np.array([[(s, u) for s in range(8) for u in (0, 1) if _NX[s, u] == t] for t in range(8)])
    for k in range(n):
        g = o @ soft[2 * k:2 * k + 2]
        c = np.stack([m[prev[:, i, 0]] + g[prev[:, i, 0], prev[:, i, 1]] for i in (0, 1)], 1)
        w = c.argmax(1)
        m = c[np.arange(8), w]
        back[k] = prev[np.arange(8), w, 0]
    s, out = int(m.argmax()), np.empty(n, np.uint8)
    for k in range(n - 1, -1, -1):
        out[k] = s >> 2
        s = back[k, s]
    return out


def channel(f):
    """Bluetooth LE channel number of an absolute frequency, or None"""
    k = round((f - 2402e6) / 2e6)
    if not 0 <= k <= 39 or abs(f - 2402e6 - k * 2e6) > .7e6:
        return None, None
    n = 37 if k == 0 else 38 if k == 12 else 39 if k == 39 else k - 1 if k < 12 else k - 2
    return n, 2402e6 + k * 2e6


def extended(p):
    """address and payload of an extended advertisement"""
    n, i, addr = p[0] & 63, 2, ""
    if n:
        fl = p[1]
        for bit, size in ((1, 6), (2, 6), (4, 1), (8, 2), (16, 3), (32, 18), (64, 1)):
            if fl & bit:
                if bit == 1:
                    addr = ":".join(f"{v:02x}" for v in p[i:i + 6][::-1])
                i += size
    return addr, p[1 + n:]


def decode_coded(x, fs, f_offset, fabs):
    """long, slow packets with error correction. Remote ID uses them for range"""
    ch, f0 = channel(fabs)
    if ch is None:
        return []
    y = extract(x, fs, f_offset + (f0 - fabs), 1.6e6, 4e6)
    d = np.convolve(np.angle(y[1:] * np.conj(y[:-1])), np.ones(4) / 4, "same")
    t = 2. * _PRE - 1
    best = (0., 0, 0)
    for o in range(4):
        s = d[o::4]
        if len(s) < len(t) + 200:
            return []
        s = np.clip(s - np.median(s), -1.2, 1.2)
        c = np.correlate(s, t, "valid") / np.sqrt(np.maximum(np.convolve(s * s, np.ones(len(t)), "valid"), 1e-9) * len(t))
        h = int(np.argmax(c))
        if c[h] > best[0]:
            best = (float(c[h]), o, h)
    if best[0] < .45:
        return []
    s = d[best[1]::4][best[2]:]
    a = s[:len(t)]
    s = s - (a[t > 0].mean() + a[t < 0].mean()) / 2
    s = s[len(t):]
    un = lambda v: (v[:len(v) // 4 * 4].reshape(-1, 4) * [-1, -1, 1, 1]).sum(1) * -1           # four sent bits -> one coded bit
    st = int(_AA[31]) << 2 | int(_AA[30]) << 1 | int(_AA[29])
    ci = _viterbi(un(s[:40]), st)
    s = s[40:]
    rate = int(ci[0]) | int(ci[1]) << 1                       # 0: 125 kb/s, 1: 500 kb/s
    if rate > 1:
        return []
    soft = un(s[:8 * 8 * 262]) if rate == 0 else s[:2 * 8 * 262]
    b = _viterbi(soft[:len(soft) // 2 * 2], 0)
    b = b ^ _white(ch, len(b))
    if len(b) < 40:
        return []
    by = np.packbits(b[:len(b) // 8 * 8], bitorder="little").tobytes()
    n = by[1]
    if len(b) < 40 + 8 * n or _crc(b[:16 + 8 * n]) != [int(v) for v in b[16 + 8 * n:40 + 8 * n]]:
        return []
    if by[0] & 15 != 7 or n < 1:
        return []
    addr, ad = extended(by[2:2 + n])
    r = {"frame": "BLE Long Range", "tx": addr, "phy": f"BLE coded {(125, 500)[rate]} kb/s ch{ch}", "random_addr": bool(by[0] & 0x40), "t": best[2] / 1e6}
    name = _name(ad)
    if name:
        r["model"] = name
    rid = remoteid.from_ble_ad(ad)
    if rid:
        r["remote_id"] = {**rid, "via": "Bluetooth 5 Long Range"}
    return [r]
