"""Hobby remote controls whose signals have been reverse engineered.

Settings come from the open-source transmitter projects DIY-Multiprotocol-TX-Module, Deviation, TinyHawkFlyskyRx and ExpressLRS.
Every hit needs a long known bit pattern, and most also pass the packet's own checksum, so Bluetooth is not mistaken for a remote.
decode_burst() reads one burst; narrow_bursts() finds signals too narrow for the main burst finder (FrSky)."""
import numpy as np
from scipy import fft as sfft, ndimage as ndi
from .dsp import extract

R = 4e6                                                             # samples/s used for the 1 MHz wide remotes


def bits(h, n=None):
    b = np.unpackbits(np.frombuffer(bytes.fromhex(h), np.uint8))
    return b if n is None else b[-n:]


def crc16(data, init=0xFFFF, poly=0x1021):
    for v in data:
        init ^= v << 8
        for _ in range(8):
            init = ((init << 1) ^ poly if init & 0x8000 else init << 1) & 0xFFFF
    return init


def pack(b):
    return np.packbits(b[:len(b) // 8 * 8]).tobytes()


# ------------------------------------------------------------------ finding a known bit pattern in an FM-demodulated burst
def demod(y, sps, taps=None):
    d = np.angle(y[1:] * np.conj(y[:-1]))
    sps = taps or sps
    return np.convolve(d, np.ones(sps) / sps, "same") if sps > 1 else d


def find(d, sps, pat, need=0.8, errs=2, where=None, both=False):
    """yields (bits from the start of the pattern on). Matching ignores carrier offset; both: accept inverted signals too."""
    t = 2. * pat - 1
    t0 = t - t.mean()
    L = len(t)
    best = []
    for o in range(0, sps, max(1, sps // 4)):
        s = d[o::sps]
        if len(s) < L + 8:
            return []
        c = np.correlate(s, t0, "valid")
        k1, k2 = np.cumsum(np.r_[0, s]), np.cumsum(np.r_[0, s * s])
        m = (k1[L:] - k1[:-L]) / L
        v = np.maximum((k2[L:] - k2[:-L]) / L - m * m, 1e-9)
        r = c / np.sqrt(v * L * (t0 @ t0))
        if where:
            r = r[:where]
        q = np.abs(r) if both else r
        for h in np.flatnonzero(q >= need):
            best.append((q[h], o, h, r[h] < 0, m[h], c[h] / (t0 @ t0)))
    out, used = [], []
    for q, o, h, inv, m, g in sorted(best, reverse=True)[:12]:
        at = o + h * sps
        if any(abs(at - u) < 3 * sps for u in used):
            continue
        used.append(at)
        s = d[o::sps][h:] - (m - t.mean() * g)
        b = ((s < 0) if inv else (s > 0)).astype(np.uint8)
        if (b[:L] != pat).sum() <= errs:
            out.append(b)
    return out


# ------------------------------------------------------------------ FlySky and Hubsan (A7105 chip)
FLYSKY = bits("55" "5475c52a")                                      # preamble tail + the ID every FlySky radio uses
_HT = [0x00, 0x16, 0x2C, 0x3A, 0x4E, 0x58, 0x62, 0x74, 0x8A, 0x9C, 0xA6, 0xB0, 0xC4, 0xD2, 0xE8, 0xFE]     # Hamming(7,4)
_HD = np.array([min(range(16), key=lambda k: bin((_HT[k] >> 1) ^ v).count("1")) for v in range(128)], np.uint8)
_HE = np.array([min(bin((c >> 1) ^ v).count("1") for c in _HT) for v in range(128)], np.uint8)


def flysky(d, sps):
    for b in find(d, sps, FLYSKY, .8, 1, both=True):
        b = b[len(FLYSKY):]
        r = {"rc": "FlySky", "id": "", "check": False}
        if len(b) >= 21 * 8 + 16:
            p = pack(b[:21 * 8 + 16])
            if crc16(p[:21], 0x1D0F) == int.from_bytes(p[21:23], "big"):
                return {**r, "rc": "FlySky AFHDS", "id": p[1:5][::-1].hex(), "check": True}
        n = min(80, len(b) // 7)                                   # AFHDS 2A sends 7 bits for every 4
        if n >= 12:
            v = b[:n * 7].reshape(-1, 7) @ (1 << np.arange(6, -1, -1))
            if (_HE[v] == 0).mean() > .5:                          # random bits fit the code 1 time in 8
                r["rc"] = "FlySky AFHDS 2A"
                q = _HD[v]
                p = ((q[0:n // 2 * 2:2] << 4) | q[1::2][:n // 2]).tobytes()
                for L in (38, 37):
                    if len(p) >= L + 2 and crc16(p[:L], 0x1D0F) == int.from_bytes(p[L:L + 2], "big"):
                        r.update(id=p[1:5][::-1].hex(), check=True, side="receiver on the aircraft" if p[0] in (0xAA, 0xAC) else "remote")
                        break
        return r
    return None


def hubsan(d, sps):
    for h in ("55201041", "aa201041"):
        for b in find(d, sps, np.r_[bits("55"), bits(h)], .8, 1, both=True):
            p = pack(b[40:40 + 128])
            if len(p) == 16 and sum(p) & 255 == 0 and any(p):
                return {"rc": "Hubsan", "id": p[11:15].hex(), "check": True}
    return None


# ------------------------------------------------------------------ toy drones: XN297 and nRF24L01 chips
XN = bits("0c710f55", 28)
_W = [1, 1, 1, 0, 0, 0, 1]
while len(_W) < 500:
    _W.append(_W[-7] ^ _W[-3])
_W = np.array(_W, np.uint8)


def xn297(d, sps):
    for b in find(d, sps, XN, .8, 1, where=130, both=True):
        b = b[28:28 + 336]
        w = b ^ _W[:len(b)]
        c = 0xFFFF
        for i in range(len(w) - 16):
            if i >= 80 and i % 8 in (0, 2):                        # plain packets are whole bytes, the enhanced kind adds 10 bits
                if (c ^ 0xFFFF) == int(w[i:i + 16] @ (1 << np.arange(15, -1, -1))):
                    p = bytes(int(f"{v:08b}"[::-1], 2) for v in pack(w[40:i])) if i % 8 == 0 else b""
                    if len(p) == 15 and p[14] == sum(p[:14]) & 255:
                        return {"rc": "Toy drone (Bayang family)", "id": pack(w[:40]).hex(), "check": True}
                    return {"rc": "Toy remote (XN297 chip)", "id": pack(w[:40]).hex(), "check": True}
            c = ((c << 1) ^ (0x1021 if ((c >> 15) ^ int(w[i])) else 0)) & 0xFFFF
    return None


def nrf24(d, sps, fast):
    for h, n, name in ((("6868688866", 16, "Toy drone (V2x2 family)"), ("7373736a6d", 16, "Toy drone (Syma X5C)")) if fast else (("6868688866", 16, "Toy drone (V2x2 family)"),)):
        a = bits(h)
        for b in find(d, sps, a, .8, 1, where=120, both=True):
            p = pack(b[40:40 + n * 8])
            if len(p) == n and any(p) and p[-1] == sum(p[:-1]) & 255:
                return {"rc": name, "id": p[7:10].hex() if "V2" in name else "", "check": True}
    if not fast:                                                    # Syma X: address starts with A2
        for b in find(d, sps, bits("aaa2"), .85, 0, where=60, both=True):
            p = pack(b[8:8 + 17 * 8])
            if len(p) == 17 and crc16(p[:15]) == int.from_bytes(p[15:], "big"):
                x = 0
                for v in p[5:14]:
                    x ^= v
                if (x + 0x55) & 255 == p[14]:
                    return {"rc": "Toy drone (Syma X)", "id": p[:5].hex(), "check": True}
    return None


# ------------------------------------------------------------------ Spektrum DSM2 / DSMX: 64-chip start codes of the CYRF6936 chip
_SOP = """83F7A82D7A4464D3 3F2C4EAA71487AC9 17FF9E213690C782 BC5D9A5BEE7F42EB 24F5DDF87A7774E7 3D707C94DC84AD95 1E6AF037527B11D4 62F52BAAFC33BFAF
405632D90FD95D97 8E4AD0A9A7FF20CA 4C979DBFB83DB5BE 0C5D24309FCA6DBD 501433DEF17895AD 0C3CFAF9F0F210C9 F4DA06DBBF4E6FB3 9E08D1AE595EE8F0
C0908FBB7C8E2B8E 8069268008F849E7 7D2D4954D08040C1 B6F2E61B805A36B4 42AE9C1CDA6705F6 9B75F7E0148DB580 BF5498B9B7305A88 35D1FC9723D4C988
E1D631265FBD4093 DC68089997AEAF8C C30E01160E3206BA E08301FAAB3E8FAC 5CD59CB8469C7D84 F1C6FE5C9DA54FB7 58B5B3DD0E28F1B0 5F303B569645F4A1
03BC6E8AEFBDFEF8 8817133B2DBF06D6 F1943021A11C88A9 D0D28EBC822FE3B4 8CFA479B83A566D0 07BD9F26C8310FB8 EF039589B471619D 40BA97D5864FCCD1""".split()
# Walkera DEVO, Nine Eagles J6 Pro and Traxxas use the same chip with other codes (sent lowest bit first, as listed)
_DEVO = """3C37CC91E2F8CC91 9BC5A10FAD39A20F EF64B02AD28FB12A 66CD7C50DD267C50 5CE1F644AD16F644 5ACCAE46B631AE46 A178DC3C9E82DC3C B98E19746F651874
DFB1C04962DFC149 97E514727F1A1472 82C790362103FF17 E2F8CC913C37CC91 AD39A20F9BC5A10F D28FB12AEF64B02A DD267C5066CD7C50 AD16F6445CE1F644
B631AE465ACCAE46 9E82DC3CA178DC3C 6F651874B98E1974 62DFC149DFB1C049""".split()
_NS = len(_SOP)
_SOP += _DEVO
# A real Walkera DEVO (RFUAV) sends something else: one half of a code, 0101, the same half again
_half = {h[i:i + 8]: None for h in _DEVO for i in (0, 8)}
_REAL = ["".join(f"{v:08b}"[::-1] for v in bytes.fromhex(h)) for h in _half]
_SOP += [bytes(int((w + "0101" + w)[i:i + 8][::-1], 2) for i in range(0, 64, 8)).hex() for w in _REAL]
_SB = np.array([np.unpackbits(np.frombuffer(bytes.fromhex(h), np.uint8), bitorder="little") for h in _SOP])
_SOPT = np.concatenate([_SB, np.array([np.unpackbits(np.frombuffer(bytes.fromhex(h), np.uint8)) for h in _SOP])]) * 2. - 1


def spektrum(d, sps):
    """start code of 64 known chips, right after a 0011 0011 preamble"""
    for o in range(0, sps, max(1, sps // 4)):
        s = d[o::sps][:220]
        if len(s) < 130:
            return None
        s = np.where(s > np.percentile(s, (15, 85)).mean(), 1., -1.)
        # 0011 pattern: each chip is the opposite of the one two chips earlier
        alt = np.convolve(s[2:] * s[:-2] < 0, np.ones(16), "valid")
        for h in np.flatnonzero(alt[:120] >= 15):
            a = h + 18                                              # end of these 16 preamble chips
            if a + 64 > len(s):
                continue
            c = _SOPT @ s[a:a + 64]
            k = int(np.argmax(np.abs(c)))
            if abs(c[k]) >= 52:                                    # at most 6 of 64 chips wrong
                k %= len(_SOP)
                return {"rc": "Spektrum DSM2/DSMX" if k < _NS else "Walkera DEVO family", "id": "", "note": f"start code {k}", "check": False}
    return None


# ------------------------------------------------------------------ ExpressLRS and other 2.4 GHz LoRa links
BW = 812500.
_CH = {}
for _sf in (5, 6, 7, 8):
    _n = 1 << _sf
    _t = np.arange(_n) / BW
    _u = np.exp(1j * np.pi * (BW * BW / _n * _t * _t - BW * _t))
    _CH[_sf] = (np.conj(_u), _u)


def lora(y):
    """y at 812.5 kS/s. The preamble is the same frequency sweep a dozen times: multiply by the opposite sweep and each one becomes the same single tone."""
    best = None
    for sf, pair in _CH.items():
        n = 1 << sf
        for off in (0, n // 2):
            k = (len(y) - off) // n
            if k < 7:
                continue
            z = y[off:off + k * n].reshape(k, n)
            e = (np.abs(z) ** 2).sum(1) * n + 1e-20
            I, Q = [], []
            for ref in pair:
                P = np.abs(sfft.fft(z * ref, axis=1)) ** 2
                i = P.argmax(1)
                I.append(i)                                         # a tone between two bins splits, so count its neighbours too
                Q.append((P[np.arange(k), i] + P[np.arange(k), (i + 1) % n] + P[np.arange(k), i - 1]) / e)
            for inv in (0, 1):
                i, q, back, run = I[inv], Q[inv], Q[1 - inv], 0
                for j in range(k + 1):
                    good = j < k and q[j] > max(.4, 12 / n)
                    if good and run and min((i[j] - i[j - 1]) % n, (i[j - 1] - i[j]) % n) <= 1:
                        run += 1
                        continue
                    # the run of equal sweeps has ended: two sync sweeps, then two sweeps the other way must follow within 6 symbols
                    if 6 <= run <= 40 and j < k:
                        m, o = float(q[j - run:j].mean()), float(back[j:j + 6].max())
                        if m > .55 and o > max(.4, 12 / n) and o > .6 * m and (best is None or m > best[0]):
                            best = (m, sf, inv)
                    run = int(good)
    return best


def read_lora(x, fs, f, fabs):
    b = lora(extract(x, fs, f, BW * .98, BW))
    if not b:
        return None
    g = (fabs - 2400.4e6) / 1e6                                     # ExpressLRS uses 80 channels, 1 MHz apart
    return {"rc": "ExpressLRS" if abs(g - round(g)) < .16 else "LoRa remote (2.4 GHz)", "id": "", "check": False, "note": f"LoRa SF{b[1]}, repeated-sweep match {b[0]:.2f}"}


def chains(bs):
    """slow LoRa sweeps look like a row of short bursts on one frequency. Joins them: (start, length, frequency)"""
    out = []
    for b in sorted((b for b in bs if .35e6 < b["bw"] < 1.5e6), key=lambda b: b["t"]):
        for c in out:
            if abs(c[2] / c[3] - b["f"]) < .4e6 and -2e-4 < b["t"] - c[1] < 1.6e-4:
                c[1], c[2], c[3] = b["t"] + b["dur"], c[2] + b["f"], c[3] + 1
                break
        else:
            out.append([b["t"], b["t"] + b["dur"], b["f"], 1])
    return [(c[0], c[1] - c[0], c[2] / c[3]) for c in out if c[3] >= 4 and c[1] - c[0] > 2e-3][:20]


# ------------------------------------------------------------------ FrSky (CC2500 chip)
D391 = bits("aad391")


def _crc_frsky(p):
    c = 0
    for v in p:
        v ^= c >> 8
        t = 0
        for i in range(8):
            if v >> i & 1:
                t ^= (0x1189, 0x2312, 0x4624, 0x8C48, 0x1081, 0x2102, 0x4204, 0x8408)[i]
        c = (c << 8 & 0xFFFF) ^ t
    return c


def frsky(x, fs, f):
    for rate, name in ((31044., "D8"), (70020., "D16"), (76900., "D16")):
        y = extract(x, fs, f, rate * 1.2 + 130e3, rate * 8)
        for b in find(demod(y, 8), 8, D391 if name == "D8" else bits("d391d391"), .8, 1, both=True):
            p = pack(b[len(D391) if name == "D8" else 32:])
            if name == "D8" and len(p) >= 20 and p[0] == 0x11 and crc16(p[:18], 0xFFFF, 0x8005) == int.from_bytes(p[18:20], "big"):
                return {"rc": "FrSky D8", "id": p[1:3].hex(), "check": True}
            if name == "D16" and len(p) >= 30 and p[0] in (0x1D, 0x20):
                n = p[0]
                ok = len(p) > n and _crc_frsky(p[3:n - 1]) == int.from_bytes(p[n - 1:n + 1], "big")
                return {"rc": "FrSky D16", "id": p[1:3].hex(), "check": bool(ok)}
    return None


# ------------------------------------------------------------------ CC2500 chip, sync word D391. Settings from the Multiprotocol
# project. (name, bits per second, shortest and longest burst in us, how often the sync word is sent)
CC2500 = [("FrSky ACCESS", 125e3, 2300, 3700, 2), ("Futaba S-FHSS", 128143., 1100, 1900, 2), ("Futaba T-FHSS Air", 128143., 1200, 2300, 1),
          ("Graupner HoTT", 249939., 2900, 4500, 2), ("Futaba T-FHSS (surface)", 384e3, 360, 640, 1)]
_DD = {1: bits("aaaaaad391"), 2: bits("aad391d391")}


def crc_low(p):
    """CRC-16, lowest bit first (0x8408)"""
    c = 0xFFFF
    for v in p:
        c ^= v
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def tfhss_code(p, fabs):
    """T-FHSS Air scrambles its bytes with the transmitter's ID and the channel number, but the checksum is of the plain bytes. Checksums are
    linear, so once the channel is taken out the difference left over depends only on the ID: it is the same in every packet of one radio."""
    n = (fabs - 2407.5e6) / 2e6 + 1
    if len(p) < 17 or not .8 < n < 31.2 or abs(n - round(n)) > .1:
        return None
    q = bytearray(p[:15])
    for i in (6, 12):
        q[i] ^= round(n)
    return f"{crc_low(q) ^ int.from_bytes(p[15:17], 'little'):04x}"


def cc2500(x, fs, f, us, fabs):
    for name, rate, lo, hi, twice in CC2500:
        if not lo <= us <= hi:
            continue
        y = extract(x, fs, f, rate * 1.15 + 170e3, rate * 8)
        for b in find(demod(y, 8), 8, _DD[twice], .8, 1, both=True):
            p = pack(b[40:])
            if name == "FrSky ACCESS" and len(p) >= 36 and p[0] == 33:
                return {"rc": name, "id": p[1:4].hex(), "check": crc16(p[:34], 0xFFFF, 0x8005) == int.from_bytes(p[34:36], "big")}
            if name == "Futaba S-FHSS" and len(p) >= 15 and p[0] in (0x80, 0x81, 0x82) and any(crc16(p[:13], i, 0x8005) == int.from_bytes(p[13:15], "big") for i in (0xFFFF, 0)):
                return {"rc": name, "id": p[1:3].hex(), "check": True}
            if name == "Futaba T-FHSS Air":
                c = tfhss_code(p, fabs)
                if c is None:
                    continue
                return {"rc": name, "id": "", "check": False, "note": f"radio code {c}"}
            return {"rc": name, "id": "", "check": False}
    return None


# ------------------------------------------------------------------ fixed headers measured from recordings (RFUAV), not from
# transmitter source code. Only the header is matched: no checksum is known and no transmitter ID can be read.
# (name, chips or symbols per second, header, burst length range in us, wrong symbols allowed)
MEASURED = [
    # 96 chips, the same on a T14SG, T16IZ and T18SZ, so it belongs to the protocol
    ("Futaba", 1.5e6, "010010111100010010000111011011110001001000011101101111000100100001110110111100010010000111011011", (1100, 1900), 6),
    # 70 bits, the same on an MK32 and an MK15, which are sold separately
    ("SIYI MK15/MK32", 1e6, "1101010110011011011101111110001101100101100101001110110110001101010100", (300, 1800), 4),
    # one radio each: part of the header may be that radio's own ID. The FrSky one is ACCESS with its sync word cut short
    ("FlySky AFHDS 3", 1.3e6, "10101010101010010000111110111000101010101010101010101010", (300, 700), 2),
    ("RadioMaster TX16S (38.4 kb/s)", 38.4e3, "0101010111100110110101011110011011101111", (8000, 10500), 1),
    ("FrSky ACCESS", 125e3, "01010101011010011100100011101001110010001001000010011111", (2300, 3600), 2),
]


def measured(x, fs, f, us):
    """looks for a measured header in one burst"""
    for name, rate, h, (lo, hi), errs in MEASURED:
        if not lo <= us <= hi:
            continue
        y = extract(x, fs, f, min(max(rate * 1.4, .4e6), 2.4e6, rate * 3.6), rate * 4)
        pat = np.array([int(c) for c in h], np.uint8)
        if find(demod(y, 4, 3), 4, pat, .8, errs, both=True):
            return {"rc": name, "id": "", "check": False}
    return None


_ALT16 = np.array([1, 0] * 8, np.uint8)


def wfly(x, fs, f, us):
    """WFLY ET series (A7105 type chip, 500 kb/s, one 0.76 ms packet each 3.6 ms). After a 1010 preamble comes the radio's own 32-bit ID,
    whose first four bits are 0; the last ID byte is sent again as the packet's fourth byte. The checksum rule is not known."""
    if not 700 <= us <= 830:
        return None
    d = demod(extract(x, fs, f, .8e6, 4e6), 8, 6)
    for b in find(d[:int(5e-4 * 4e6)], 8, _ALT16, .85, 0, both=True):
        e = np.flatnonzero(b[1:] == b[:-1])
        if not len(e) or e[0] < 13:
            continue
        q = b[e[0] + 1:e[0] + 65]                                  # the ID starts with zeros, so it begins right after the last change
        q = pack(q ^ q[0]) if len(q) == 64 else b""
        if q and q[0] < 16 and q[3] == q[7] and any(q[1:4]) and len(set(q)) > 4:
            return {"rc": "WFLY", "id": q[:4].hex(), "check": False}
    return None


# ------------------------------------------------------------------ entry points
def decode_burst(x, fs, f, bw, us, fabs):
    """one burst cut out of the recording. Returns a list with at most one frame."""
    if bw > 2.6e6 or us < 130:
        return []
    y = extract(x, fs, f, min(max(bw * 1.25, .7e6), 2.2e6), R)
    r = None
    d8 = demod(y, 8)
    if bw > .25e6:
        r = flysky(d8, 8)
    if r is None and bw > .55e6:
        d4 = demod(extract(x, fs, f, min(max(bw * 1.5, 1.3e6), 2.2e6), R), 4, 3)                                       # shorter average: these signals blur one bit into the next
        r = xn297(d4, 4) or nrf24(d4, 4, True) or spektrum(d4, 4)
    if r is None and bw < 1.3e6:
        d16 = demod(y, 16)
        r = xn297(d16, 16) or nrf24(d16, 16, False)
        if r is None and us > 1200:
            r = hubsan(demod(y, 40), 40)
    if r is None:
        r = cc2500(x, fs, f, us, fabs) or measured(x, fs, f, us) or (wfly(x, fs, f, us) if bw < 1.2e6 else None)
    if r is None and .5e6 < bw < 1.4e6 and us > 350:
        r = read_lora(x, fs, f, fabs)
    return [{"type": "RC remote", "frame": r["rc"], **r}] if r else []


def narrow_bursts(x, fs, half, snr_db=8.):
    """(start s, length s, frequency) of steady signals about 30-400 kHz wide and at least 1.2 ms long"""
    n = 512 if fs > 14e6 else 256
    k = max(4, int(3.2e-4 * fs / n))
    m = len(x) // (n * k)
    if m < 8:
        return []
    P = np.abs(sfft.fft(x[:m * k * n].reshape(-1, n) * np.hanning(n).astype(np.float32), axis=1)) ** 2
    P = P.reshape(m, k, n).mean(1)
    P = sfft.fftshift(P, axes=1)
    fl = np.maximum(np.percentile(P, 25, axis=0), np.percentile(P, 10))
    f = (np.arange(n) - n // 2) * fs / n
    M = (P > fl * 10 ** (snr_db / 10)) & (np.abs(f) < half) & (np.abs(f) > 3 * fs / n)
    # The skirts of a strong signal also rise above the noise and make it look wide. So look a second time with everything
    # more than 15 dB below the strongest point within 1.5 MHz left out.
    top = ndi.maximum_filter1d(P, 2 * int(1.5e6 / fs * n) + 1, axis=1)
    T, out = k * n / fs, []
    for A in (M, M & (P > top * .0316)):
        lab, c = ndi.label(A)
        for s in ndi.find_objects(lab):
            h, w = s[0].stop - s[0].start, (s[1].stop - s[1].start) * fs / n
            if 1.2e-3 <= h * T <= 1.05e-2 and w <= .75e6:
                q = P[s].sum(0)
                q = q * (q > .1 * q.max())
                b = (s[0].start * T, h * T, float((q * f[s[1]]).sum() / q.sum()))
                if not any(abs(b[2] - o[2]) < 2e5 and b[0] < o[0] + o[1] and o[0] < b[0] + b[1] for o in out):
                    out.append(b)
    return sorted(out, key=lambda q: -q[1])[:100]
