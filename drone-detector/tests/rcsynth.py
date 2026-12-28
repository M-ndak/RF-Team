"""Test signals for the hobby remotes, written from the transmitter side (dronedet/rc.py is the receiver side)."""
import numpy as np
from dronedet.rc import MEASURED


def gfsk(b, rate, dev, fs=20e6, bt=.5):
    n = int(round(len(b) * fs / rate))
    f = (2. * np.asarray(b) - 1)[np.minimum((np.arange(n) * rate / fs).astype(int), len(b) - 1)]
    s = .1325 / bt * fs / rate
    k = np.arange(-int(4 * s) - 1, int(4 * s) + 2)
    g = np.exp(-.5 * (k / s) ** 2)
    return np.exp(2j * np.pi * np.cumsum(np.convolve(f, g / g.sum(), "same")) * dev / fs)


def by(h):
    return np.unpackbits(np.frombuffer(bytes(h) if not isinstance(h, str) else bytes.fromhex(h), np.uint8))


def crc(p, c, poly=0x1021):
    for v in p:
        for i in range(8):
            t = (c >> 15) ^ (v >> (7 - i) & 1)
            c = (c << 1 & 0xFFFF) ^ (poly if t else 0)
    return c


def flysky2a(rng, tx="1a2b3c4d", first=0x58, fs=20e6):
    p = bytes([first]) + bytes.fromhex(tx)[::-1] + rng.bytes(33)
    p += crc(p, 0x1D0F).to_bytes(2, "big")
    G = [0b0001011, 0b0010110, 0b0100111, 0b1000101]                 # code words of 1, 2, 4 and 8
    o = []
    for v in p:
        for q in (v >> 4, v & 15):
            w = 0
            for i in range(4):
                w ^= G[i] if q >> i & 1 else 0
            o += [w >> (6 - i) & 1 for i in range(7)]
    return gfsk(np.r_[by("55555555"), by("5475c52a"), o], 500e3, 186e3, fs)


def flysky1(rng, tx="1a2b3c4d", fs=20e6):
    p = b"\x55" + bytes.fromhex(tx)[::-1] + rng.bytes(16)
    return gfsk(np.r_[by("55555555"), by("5475c52a"), by(p + crc(p, 0x1D0F).to_bytes(2, "big"))], 500e3, 186e3, fs)


def hubsan(rng, fs=20e6):
    p = bytes([0x20, 0]) + rng.bytes(9) + bytes.fromhex("db042679")
    return gfsk(np.r_[by("55555555"), by("55201041"), by(p + bytes([-sum(p) & 255]))], 100e3, 186e3, fs)


def bayang(rng, fs=20e6):
    p = bytes([0xA5]) + rng.bytes(13)
    p += bytes([sum(p) & 255])
    a = bytes([1, 2, 3, 4, 5]) + bytes(int(f"{v:08b}"[::-1], 2) for v in p)
    a += (crc(a, 0xFFFF) ^ 0xFFFF).to_bytes(2, "big")
    s = 0b1110001                                                    # x^7 + x^3 + 1
    w = []
    for _ in range(len(a) * 8):
        w.append(s >> 6)
        s = (s << 1 & 127) | ((s >> 6) ^ (s >> 2) & 1)
    return gfsk(np.r_[by("aa"), by("0c710f55")[4:], by(a) ^ np.array(w, np.uint8)], 1e6, 170e3, fs)


def symax(rng, fs=20e6):
    p = rng.bytes(9)
    x = 0
    for v in p:
        x ^= v
    a = bytes.fromhex("a211223300") + p + bytes([(x + 0x55) & 255])
    return gfsk(np.r_[by("aa"), by(a), by(crc(a, 0xFFFF).to_bytes(2, "big"))], 250e3, 160e3, fs)


def dsmx(rng, fs=20e6):
    code = np.unpackbits(np.frombuffer(bytes.fromhex("BC5D9A5BEE7F42EB"), np.uint8), bitorder="little")
    return gfsk(np.r_[np.tile([1, 1, 0, 0], 16), code, rng.integers(0, 2, 64 * 18)], 1e6, 270e3, fs)


def d8(rng, fs=20e6):
    p = bytes([0x11, 0x5A, 0xC3]) + rng.bytes(15)
    return gfsk(np.r_[by("aaaaaaaa"), by("d391"), by(p + crc(p, 0xFFFF, 0x8005).to_bytes(2, "big"))], 31044., 31.7e3, fs)


def d16(rng, fs=20e6):
    p = bytes([0x1D, 0x5A, 0xC3]) + rng.bytes(25)
    T = [0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7]
    c = 0
    for v in p[3:]:
        i = (c >> 8) ^ v
        c = (c << 8 & 0xFFFF) ^ T[i & 15] ^ 0x1081 * (i >> 4)
    return gfsk(np.r_[by("aaaaaaaa"), by("d391d391"), by(p + c.to_bytes(2, "big"))], 70020., 57e3, fs)


def elrs(rng, sf=6, n_payload=40, inv=False, fs=20e6):
    """LoRa: 12 rising sweeps, two sync sweeps, 2.25 falling ones, then data"""
    B, N = 812500., 1 << sf
    n = int(round(N / B * fs))
    t = np.arange(n) / fs

    def up(s):
        f0 = (s / N * B + B * B / N * t) % B - B / 2
        return np.exp(2j * np.pi * np.cumsum(f0) / fs)
    o = [up(0)] * 12 + [up(8), up(16)] + [np.conj(up(0))] * 2 + [np.conj(up(0))[:n // 4]] + [up(int(s)) for s in rng.integers(0, N, n_payload)]
    y = np.concatenate(o)
    return np.conj(y) if inv else y


def _measured(rng, name, header, rate, dev, total, lead, fs):
    """the measured header followed by random data (only shows that the pipeline finds it, not that the header is right)"""
    h = np.array([int(c) for c in header], np.uint8)
    return gfsk(np.r_[lead, h, rng.integers(0, 2, total - len(lead) - len(h))], rate, dev, fs)


def _h(name):
    return next(m[2] for m in MEASURED if m[0] == name)


def siyi_mk(rng, fs=20e6):
    return _measured(rng, "SIYI", _h("SIYI MK15/MK32"), 1e6, 250e3, 404, np.tile([1, 0], 6).astype(np.uint8), fs)


def tx16s(rng, fs=20e6):
    return _measured(rng, "TX16S", _h("RadioMaster TX16S (38.4 kb/s)"), 38.4e3, 40e3, 356, np.tile([0, 1], 10).astype(np.uint8), fs)


def flrc(rng, fs=20e6, rate=1300e3, n=390):
    """SX1280 packet: preamble, the fixed 21 bits, a 32-bit sync word, data"""
    m = np.array([int(c) for c in "001000011111011100010"], np.uint8)
    return gfsk(np.r_[np.arange(32) % 2, m, by("97fe5366"), rng.integers(0, 2, n - 85)].astype(np.uint8), rate, rate / 4, fs, 1.)


def flrc_slow(rng, fs=20e6):
    return flrc(rng, fs, 325e3, 512)


def wfly(rng, fs=20e6):
    """ID first, then a 32-byte packet whose fourth byte repeats the ID's last"""
    p = bytes.fromhex("00127380") + rng.bytes(3) + b"\x80" + rng.bytes(34)
    return gfsk(np.r_[np.arange(40) % 2 ^ 1, by(p)].astype(np.uint8), 5e5, 190e3, fs, .7)


def oqpsk(payload, fs=20e6):
    """IEEE 802.15.4 frame (Zigbee's format) with its checksum"""
    from dronedet import zigbee
    from scipy.signal import resample_poly
    b = bytes(4) + b"\xa7" + bytes([len(payload) + 2]) + payload + zigbee.crc(payload).to_bytes(2, "little")
    c = zigbee._C0
    ch = np.concatenate([np.roll(c, 4 * (k % 8)) ^ (np.tile([0, 1], 16) if k > 7 else 0) for v in b for k in (v & 15, v >> 4)])
    y, h = np.zeros(4 * len(ch) + 8, complex), np.sin(np.pi * np.arange(8) / 8)
    for i, v in enumerate(2 * ch - 1):
        y[4 * i:4 * i + 8] += v * h * (1 if i % 2 == 0 else 1j)
    return resample_poly(y, 5, 2)


def jr(rng, fs=20e6):
    return oqpsk(b"\x41\xcc" + bytes(5) + bytes.fromhex("d48006") + rng.bytes(47))


def futaba(rng, fs=20e6):
    return _measured(rng, "Futaba", _h("Futaba"), 1.5e6, 500e3, 2130, np.ones(23, np.uint8), fs)


def el18(rng, fs=20e6):
    return _measured(rng, "EL18", _h("FlySky AFHDS 3"), 1.3e6, 375e3, 580, np.tile([1, 0], 16).astype(np.uint8), fs)


def _cc(p, rate, dev, fs):
    return gfsk(np.r_[by("aaaaaaaa"), by("d391d391"), by(p)], rate, dev, fs, 1.)


def access(rng, fs=20e6):
    p = bytes([33, 0x5A, 0xC3, 0x01]) + rng.bytes(30)
    return _cc(p + crc(p, 0xFFFF, 0x8005).to_bytes(2, "big"), 125e3, 69.8e3, fs)


def sfhss(rng, fs=20e6):
    p = bytes([0x81, 0x5A, 0xC3]) + rng.bytes(10)
    return _cc(p + crc(p, 0xFFFF, 0x8005).to_bytes(2, "big"), 128143., 38.1e3, fs)


def _cc1(p, rate, dev, fs):
    return gfsk(np.r_[by("aaaaaaaa"), by("d391"), by(p)], rate, dev, fs, 1.)


def tfhss_air(rng, fs=20e6, n=None, tx=b"\x12\x34\x56\x78"):
    from dronedet.rc import crc_low
    n = n or 15
    p = rng.bytes(15)
    m = [tx[0], tx[1], tx[2], tx[3], 0, n]
    k = bytes([p[0]] + [p[i] ^ m[(i - 1) % 6] for i in range(1, 15)])
    return _cc1(k + crc_low(p).to_bytes(2, "little"), 128143., 38.1e3, fs)


def tfhss_car(rng, fs=20e6):
    return _cc1(rng.bytes(14), 384e3, 96e3, fs)


def hott(rng, fs=20e6):
    return _cc(rng.bytes(104), 249939., 62.5e3, fs)                 # the payload is error-coded; only the header is read


def devo(rng, fs=20e6):
    code = np.unpackbits(np.frombuffer(bytes.fromhex("66CD7C50DD267C50"), np.uint8), bitorder="little")
    return gfsk(np.r_[np.tile([1, 1, 0, 0], 16), code, rng.integers(0, 2, 64 * 18)], 1e6, 270e3, fs)


def x20r(rng, fs=20e6):
    return _measured(rng, "X20R", _h("FrSky ACCESS"), 125e3, 75e3, 356, np.r_[1, 1, 1, 1, np.tile([0, 1], 12)].astype(np.uint8), fs)


NEW = {"FrSky ACCESS": (access, 7., .3e6), "Futaba S-FHSS": (sfhss, 6.8, .2e6), "Futaba T-FHSS Air": (tfhss_air, 15., .2e6), "Futaba T-FHSS (surface)": (tfhss_car, 3., .6e6),
       "Graupner HoTT": (hott, 10., .4e6), "Walkera DEVO family": (devo, 2.4, 1.4e6), "SIYI MK15/MK32": (siyi_mk, 2.5, 1.2e6), "RadioMaster TX16S (38.4 kb/s)": (tx16s, 19.9, .2e6),
       "FLRC remote": (flrc, 2.95, 1.6e6), "FLRC remote (325 kb/s)": (flrc_slow, 12., .5e6), "WFLY": (wfly, 3.6, .7e6), "JR DMSS": (jr, 7., 2.2e6)}
ALL = {**NEW, "Futaba": (futaba, 3., 1.5e6), "FlySky AFHDS 3": (el18, 3., 1.4e6), "FrSky ACCESS (header only)": (x20r, 9., .5e6), "FlySky AFHDS 2A": (flysky2a, 3.85, .6e6), "FlySky AFHDS": (flysky1, 1.51, .6e6), "Hubsan": (hubsan, 10., .5e6), "Toy drone (Bayang family)": (bayang, 2., 1e6),
       "Toy drone (Syma X)": (symax, 4., .6e6), "Spektrum DSM2/DSMX": (dsmx, 11., 1.4e6), "FrSky D8": (d8, 9., .1e6), "FrSky D16": (d16, 9., .2e6), "ExpressLRS": (elrs, 4., .8e6), "ExpressLRS 50 Hz": (lambda r: elrs(r, 8, 30), 20., .8e6)}
