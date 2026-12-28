"""Signal generators used by the self test (independent modulators for each decoder)."""
import struct, zlib
import numpy as np
from scipy.signal import resample_poly
from dronedet import wifi, ble


def fcs(p):
    return p + zlib.crc32(p).to_bytes(4, "little")


def rid_pack():
    basic = bytes([0x02, 0x12]) + b"TEST1234567890ABCDEF" + b"\0" * 3
    loc = bytes([0x12, 0x20, 90, 40, 0]) + struct.pack("<iiHHHBBHBx", int(18.52e7), int(73.85e7), 2100, 2200, 2160, 0, 0, 0, 0)
    syst = bytes([0x42, 0]) + struct.pack("<ii", int(18.53e7), int(73.86e7)) + b"\0" * 15
    m = [x[:25].ljust(25, b"\0") for x in (basic, loc, syst)]
    return bytes([0xF2, 25, 3]) + b"".join(m), m


def beacon(ssid=b"TELLO-TEST", src="60601f112233", rid=True):
    a = bytes.fromhex(src)
    b = b"\x80\0\0\0" + b"\xff" * 6 + a + a + b"\0\0" + b"\0" * 8 + b"\x64\0\x01\0" + bytes([0, len(ssid)]) + ssid + b"\x03\x01\x06"
    if rid:
        v = bytes.fromhex("fa0bbc0d") + b"\x01" + rid_pack()[0]
        b += bytes([221, len(v)]) + v
    return fcs(b)


def _conv(b):
    s = 0
    o = []
    for x in b:
        r = (int(x) << 6) | s
        o += [bin(r & 0o133).count("1") & 1, bin(r & 0o171).count("1") & 1]
        s = r >> 1
    return np.array(o)


def ofdm6(psdu):
    """802.11a 6 Mb/s at 20 MS/s"""
    F = np.zeros(64, complex)
    for k, v in {-24: 1, -20: -1, -16: 1, -12: -1, -8: -1, -4: 1, 4: -1, 8: -1, 12: 1, 16: 1, 20: 1, 24: 1}.items():
        F[k % 64] = v * (1 + 1j) * np.sqrt(13 / 6)
    st = np.fft.ifft(F) * 64 / np.sqrt(52)
    lt = wifi.LTF_T
    out = [np.tile(st, 3)[:160], lt[-32:], lt, lt]

    def sym(bits, k):
        X = np.zeros(64, complex)
        inter = np.empty(48, int)
        inter[wifi._deint(48, 1)] = bits
        X[wifi.DATA % 64] = 2. * inter - 1
        X[wifi.PIL % 64] = np.array([1, 1, 1, -1]) * wifi.PSEQ[k % 127]
        t = np.fft.ifft(X) * 64 / np.sqrt(52)
        return np.r_[t[-16:], t]
    n = len(psdu)
    sg = [1, 1, 0, 1, 0] + [(n >> i) & 1 for i in range(12)]
    sg += [sum(sg) % 2] + [0] * 6
    out.append(sym(_conv(sg), 0))
    b = np.r_[np.zeros(16, int), np.unpackbits(np.frombuffer(psdu, np.uint8), bitorder="little"), np.zeros(6, int)]
    ns = -(-len(b) // 24)
    b = np.r_[b, np.zeros(ns * 24 - len(b), int)]
    s = [1, 0, 1, 1, 1, 0, 1]
    c = np.empty_like(b)
    for i in range(len(b)):
        f = s[-7] ^ s[-4]
        s.append(f)
        c[i] = b[i] ^ f
    c[16 + 8 * n:22 + 8 * n] = 0
    e = _conv(c)
    for k in range(ns):
        out.append(sym(e[48 * k:48 * k + 48], k + 1))
    return np.concatenate(out)


def dsss1(psdu):
    """802.11b 1 Mb/s long preamble at 22 MS/s"""
    us = len(psdu) * 8
    h = [(v >> i) & 1 for v in (10, 0, us & 255, us >> 8) for i in range(8)]
    crc = 0xFFFF
    for x in h:
        f = (crc >> 15) ^ x
        crc = ((crc << 1) & 0xFFFF) ^ (0x1021 if f else 0)
    crc ^= 0xFFFF
    h += [(crc >> (15 - i)) & 1 for i in range(16)]
    b = [1] * 128 + [(0xF3A0 >> i) & 1 for i in range(16)] + h + list(np.unpackbits(np.frombuffer(psdu, np.uint8), bitorder="little"))
    s = [1, 1, 0, 1, 1, 0, 0]
    ph, o = 1, []
    for x in b:
        c = int(x) ^ s[-4] ^ s[-7]
        s.append(c)
        ph *= -1 if c else 1
        o.append(ph)
    return np.kron(np.array(o, float), np.repeat(wifi.BARK, 2)).astype(complex)


def ble_adv(ad, addr="c0ffee112233", ch=38, random=True):
    """BLE 1M GFSK at 8 MS/s"""
    p = bytes([0x42 if random else 0x02, 6 + len(ad)]) + bytes.fromhex(addr)[::-1] + ad
    b = np.unpackbits(np.frombuffer(p, np.uint8), bitorder="little")
    b = np.r_[b, ble._crc(b)].astype(np.uint8)
    b = b ^ ble._white(ch, len(b))
    b = np.r_[[0, 1] * 4, ble._AA, b]
    f = np.repeat(2. * b - 1, 8)
    g = np.exp(-0.5 * (np.arange(-12, 13) / 8 / 0.265) ** 2)
    f = np.convolve(f, g / g.sum(), "same")
    return np.exp(1j * np.cumsum(f) * 2 * np.pi * 250e3 / 8e6)


def lte_burst(sc=72, nsym=7, rng=None, zc=False):
    """15 kHz OFDM burst like DJI OcuSync, at 15.36 MS/s"""
    rng = rng or np.random.default_rng(0)
    o = []
    for k in range(nsym):
        X = np.zeros(1024, complex)
        i = np.r_[-(sc // 2):0, 1:sc // 2 + 1] % 1024
        X[i] = ((rng.integers(0, 2, len(i)) * 2 - 1) + 1j * (rng.integers(0, 2, len(i)) * 2 - 1))
        t = np.fft.ifft(X) * 1024 / np.sqrt(2 * sc)
        c = 80 if k % 7 == 0 else 72
        o += [t[-c:], t]
    return np.concatenate(o)


def mavic2_burst(rng):
    """Mavic 2 style control burst at 1.92 MS/s: 7 symbols of 133 samples, the 2nd and 7th its sync sequence"""
    from dronedet.oc2 import symbol
    def sym():
        X = np.zeros(128, complex)
        X[np.r_[-36:0, 1:37] % 128] = np.exp(2j * np.pi * rng.random(72))
        t = np.fft.ifft(X) * 128 / np.sqrt(72)
        return np.r_[t[-5:], t]
    a = [sym() for _ in range(7)]
    a[1] = a[6] = symbol()
    return np.concatenate(a)


def wifi6(rng, ms, ru, gi=3.2):
    """802.11ax symbols at 20 MS/s: 12.8 us plus the guard interval, on ru of the 242 tones"""
    q = np.arange(-122, 123)
    q = q[abs(q) > 1]
    if ru < 242:
        a = int(rng.integers(0, 242 // ru))
        q = q[a * ru:a * ru + ru]
    g, lv, o = int(gi * 20), np.array([-3, -1, 1, 3]) / np.sqrt(10), []
    for _ in range(int(ms * 1e3 / (12.8 + gi))):
        X = np.zeros(256, complex)
        X[q] = rng.choice(lv, len(q)) + 1j * rng.choice(lv, len(q))
        t = np.fft.ifft(X) * 256 / np.sqrt(len(q))
        o.append(np.r_[t[-g:], t])
    return np.concatenate(o)


def bt_burst(us=1250, rng=None):
    rng = rng or np.random.default_rng(1)
    f = np.repeat(2. * rng.integers(0, 2, us) - 1, 8)
    g = np.exp(-0.5 * (np.arange(-12, 13) / 8 / 0.265) ** 2)
    return np.exp(1j * np.cumsum(np.convolve(f, g / g.sum(), "same")) * 2 * np.pi * 160e3 / 8e6)


def place(x, s, fs_s, fs, t0, f, amp=1.0):
    """add signal s (rate fs_s) into x (rate fs) at t0 seconds, offset f Hz"""
    from fractions import Fraction
    r = Fraction(fs / fs_s).limit_denominator(2000)
    y = resample_poly(s, r.numerator, r.denominator) if r != 1 else s
    i = int(t0 * fs)
    y = y[:max(0, len(x) - i)]
    x[i:i + len(y)] += amp * y * np.exp(2j * np.pi * f * np.arange(len(y)) / fs)
    return x


def noise(n, sd=0.05, seed=0):
    r = np.random.default_rng(seed)
    return sd / np.sqrt(2) * (r.standard_normal(n) + 1j * r.standard_normal(n))


# Frames built by the official opendroneid-core-c library (Apache-2.0) with made-up values, so the decoder is checked
# against someone else's encoder and not only against the one above.
OFFICIAL = {
    "beacon": "80000000ffffffffffff0211223344550211223344550000d19361320000000064002004000b5249442d4558414d504c4501018cdd85fa0bbc0d07f2190502123135383146304558414d504c45303030303030310000001222231e0120fd090b58a3052ca80cd00c70080000150e000032004578616d706c6520666c69676874000000000000000000420070c6090bf060052c0100000000000000300c000000000052004f50455241544f522d4558414d504c4500000000000000",
    "nan": "d0000000516f9a010000021122334455506f9a0100ff00000409506f9a13038b008869199d92090100108107f2190502123135383146304558414d504c45303030303030310000001222231e0120fd090b58a3052ca80cd00c70080000150e000032004578616d706c6520666c69676874000000000000000000420070c6090bf060052c0100000000000000300c000000000052004f50455241544f522d4558414d504c45000000000000000e040001000207",
    "basic": "02123135383146304558414d504c4530303030303031000000",
    "loc": "1222231e0120fd090b58a3052ca80cd00c70080000150e0000",
    "sys": "420070c6090bf060052c0100000000000000300c0000000000",
}


def remote_id_example(fs=30e6, seconds=0.4):
    """a recording at 2437 MHz of one pretend drone sending Remote ID over Wi-Fi beacon, Wi-Fi NAN and Bluetooth"""
    x = noise(int(seconds * fs), .05)
    for k, t in enumerate(np.arange(.01, seconds - .01, .1)):
        place(x, ofdm6(fcs(bytes.fromhex(OFFICIAL["beacon"]))), 20e6, fs, t, 0., .4)
        place(x, ofdm6(fcs(bytes.fromhex(OFFICIAL["nan"]))), 20e6, fs, t + .03, 0., .4)
        for j, m in enumerate(("basic", "loc", "sys")):
            ad = bytes([30, 0x16, 0xFA, 0xFF, 0x0D, k]) + bytes.fromhex(OFFICIAL[m])
            place(x, ble_adv(ad), 8e6, fs, t + .05 + .01 * j, -11e6, .3)
    return x


def flrc_stream(seconds, rng, fs=20e6, fc=2437e6, half=9e6, period=1e-3, snr_amp=1.):
    """ExpressLRS F1000: a 388 us packet every ms, on a new channel every second packet"""
    from rcsynth import gfsk
    FLRC21 = np.array([int(c) for c in "001000011111011100010"])
    x, sync, t = np.zeros(int(seconds * fs), complex), rng.integers(0, 2, 32), .0005
    while t < seconds - 5e-4:
        ch = 2400.4e6 + 1e6 * int(rng.integers(0, 80)) - fc
        for _ in range(2):
            if abs(ch) < half - .5e6 and t < seconds - 5e-4:
                place(x, gfsk(np.r_[np.arange(32) % 2, FLRC21, sync, rng.integers(0, 2, 167)], 650e3, 162.5e3, fs, 1.), fs, fs, t, ch + rng.uniform(-2e4, 2e4), snr_amp)
            t += period
    return x


def analog(seconds, rng, fs=20e6, line=64e-6, dev=3e6):
    """FM picture signal: sync pulse, then a slowly changing picture line"""
    n = int(seconds * fs)
    t = np.arange(n) / fs
    ph, row = t % line, (t / line).astype(int)
    tex = np.convolve(rng.standard_normal(400), np.ones(12) / 12, "same")
    v = np.where(ph < 4.7e-6, -.3, np.where(ph < 10e-6, 0., .35 + .6 * np.interp((ph - 10e-6) / (line - 10e-6), np.linspace(0, 1, 400), tex) + .05 * np.sin(row / 40)))
    return np.exp(2j * np.pi * np.cumsum(v - .2) * dev / fs)


def ble_coded(ad, addr="c0ffee112233", ch=8, s8=True, random=True):
    """Bluetooth 5 Long Range packet (written from the specification) at 8 MS/s"""
    p = bytes([7 | (0x40 if random else 0), 0]) + bytes([7 | 0, 1]) + bytes.fromhex(addr)[::-1] + ad
    p = bytes([p[0], len(p) - 2]) + p[2:]
    b = np.unpackbits(np.frombuffer(p, np.uint8), bitorder="little")
    b = np.r_[b, ble._crc(b)].astype(np.uint8)
    b = np.r_[b ^ ble._white(ch, len(b)), [0, 0, 0]].astype(np.uint8)
    pre = np.tile([0, 0, 1, 1, 1, 1, 0, 0], 10)
    head = ble._spread(ble._conv(np.r_[ble._AA, [0, 0] if s8 else [1, 0], [0, 0, 0]].astype(np.uint8)))
    body = ble._conv(b)
    f = np.repeat(2. * np.r_[pre, head, ble._spread(body) if s8 else body] - 1, 8)
    g = np.exp(-0.5 * (np.arange(-12, 13) / 8 / 0.265) ** 2)
    return np.exp(1j * np.cumsum(np.convolve(f, g / g.sum(), "same")) * 2 * np.pi * 250e3 / 8e6)


def droneid_burst(payload):
    """a whole DroneID broadcast at 15.36 MS/s from 91 or fewer payload bytes: checksum, turbo code, scrambling, QPSK, sync symbols"""
    from dronedet import droneid as d
    by_ = payload + bytes(173 - len(payload))
    by_ += d._crc24a(by_).to_bytes(3, "big")
    u = np.unpackbits(np.frombuffer(by_, np.uint8)).astype(int)
    i = np.arange(d.K, dtype=np.int64)

    def rsc(b):
        s, par = 0, []
        for v in b:
            par.append(d._PAR[s, v])
            s = d._NXT[s, v]
        xt, zt = [], []
        for _ in range(3):
            v = ((s >> 1) & 1) ^ (s & 1)                             # the input that empties the register
            xt.append(v)
            zt.append(d._PAR[s, v])
            s = d._NXT[s, v]
        return par, xt, zt
    p1, x1, z1 = rsc(u)
    p2, x2, z2 = rsc(u[(43 * i + 88 * i * i) % d.K])
    c = np.r_[u, [x1[0], z1[1], x2[0], z2[1]], p1, [z1[0], x1[2], z2[0], x2[2]], p2, [x1[1], z1[2], x2[1], z2[2]]].astype(int)
    e = np.resize(c[d._rate_map()], 7200) ^ d.gold()
    q = ((1 - 2 * e[0::2]) + 1j * (1 - 2 * e[1::2])) / np.sqrt(2)
    r = np.random.default_rng(3)
    first = np.exp(2j * np.pi * r.random(600))
    k, o = 0, []
    for n in range(9):
        X = np.zeros(1024, complex)
        if n in (3, 5):
            v = d.zc_freq(600 if n == 3 else 147)
        elif n == 0:
            v = first
        else:
            v, k = q[k * 600:k * 600 + 600], k + 1
        X[d.BINS % 1024] = v
        t = np.fft.ifft(X) * 1024 / np.sqrt(600)
        o += [t[-d.CPS[n]:], t]
    return np.concatenate(o)


def droneid_payload(lat=18.5204, lon=73.8567, alt=600., height=40., vn=5., ve=5., vu=-1., heading=123.4, serial=b"1WNTEST0000001", kind=66, gps=1766600000000):
    import struct
    from dronedet import droneid as d
    g = lambda a: int(round(a * 174533))
    p = struct.pack("<BBBHH16siihhhhhhQiiiiBB20s", 88, 0x10, 2, 7, 0x7F5, serial, g(lon), g(lat), int(alt), int(round(height * 10)), int(vn * 100), int(ve * 100), int(vu * 100),
                    int(round((heading if heading <= 180 else heading - 360) * 100)), gps, g(lat - .001), g(lon + .001), g(lon), g(lat - .002), kind, 0, b"")
    return p + d._crc16(p).to_bytes(2, "little")
