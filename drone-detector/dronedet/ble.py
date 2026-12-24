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


def _name(ad):
    """the device name, such as DJI-AIR3S-1A2B"""
    i = 0
    while i + 1 < len(ad) and ad[i]:
        if ad[i + 1] in (8, 9):
            return "".join(c for c in ad[i + 2:i + 1 + ad[i]].decode("utf8", "replace") if c.isprintable())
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
