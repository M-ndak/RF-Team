"""Minimal 802.11 receiver: legacy OFDM (6-54 Mb/s, also 5/10 MHz clocked) and DSSS 1/2 Mb/s.

That covers beacons, probes, action frames and most control/management traffic, which is where
MAC addresses, network names and Remote ID live. 802.11n/ac/ax payloads are NOT demodulated.
Every frame returned has passed its 32-bit checksum.
"""
import zlib
import numpy as np
from .dsp import extract
from . import native, remoteid

LSTS = np.r_[np.arange(-26, 0), np.arange(1, 27)]
_L = np.array([1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,
               1,-1,-1,1,1,-1,1,-1,1,-1,-1,-1,-1,-1,1,1,-1,-1,1,-1,1,-1,1,1,1,1.])
PIL = np.array([-21, -7, 7, 21])
DATA = np.array([k for k in LSTS if k not in PIL])
_X = np.zeros(64, complex)
_X[LSTS % 64] = _L
LTF_T = np.fft.ifft(_X) * 64 / np.sqrt(52)
_s = np.ones(7, int)
_p = []
for _ in range(127):
    _b = _s[6] ^ _s[3]
    _p.append(1 - 2 * _b)
    _s = np.r_[_b, _s[:6]]
PSEQ = np.array(_p)
RATES = {0b1101: (6, 1, "1/2"), 0b1111: (9, 1, "3/4"), 0b0101: (12, 2, "1/2"), 0b0111: (18, 2, "3/4"),
         0b1001: (24, 4, "1/2"), 0b1011: (36, 4, "3/4"), 0b0001: (48, 6, "2/3"), 0b0011: (54, 6, "3/4")}
_PUN = {"1/2": [1, 1], "2/3": [1, 1, 1, 0], "3/4": [1, 1, 1, 0, 0, 1]}

_o = np.zeros((64, 2, 2))
_n = np.zeros((64, 2), int)
for s in range(64):
    for u in (0, 1):
        r = (u << 6) | s
        _o[s, u] = [1 - 2 * (bin(r & 0o133).count("1") & 1), 1 - 2 * (bin(r & 0o171).count("1") & 1)]
        _n[s, u] = r >> 1
_PV = np.array([[(t << 1) & 63, ((t << 1) & 63) | 1] for t in range(64)])
_IU = np.arange(64) >> 5
_BM = np.stack([_o[_PV[:, i], _IU] for i in (0, 1)], 1)     # [state, branch, 2]


def viterbi(llr):
    """llr > 0 means bit 0"""
    if native.lib:
        return native.viterbi(llr)
    n = len(llr) // 2
    l = llr[:2 * n].reshape(n, 2)
    bm = np.einsum("sbc,nc->nsb", _BM, l)
    m = np.full(64, -1e9)
    m[0] = 0
    dec = np.empty((n, 64), np.uint8)
    for k in range(n):
        c = m[_PV] + bm[k]
        d = c[:, 1] > c[:, 0]
        m = np.where(d, c[:, 1], c[:, 0])
        dec[k] = d
        if k % 64 == 0:
            m -= m.max()
    s = int(np.argmax(m))
    out = np.empty(n, np.uint8)
    for k in range(n - 1, -1, -1):
        out[k] = s >> 5
        s = ((s << 1) & 63) | dec[k, s]
    return out


def _deint(ncbps, nb):
    s = max(nb // 2, 1)
    k = np.arange(ncbps)
    i = (ncbps // 16) * (k % 16) + k // 16
    j = s * (i // s) + (i + ncbps - (16 * i) // ncbps) % s
    return j


def _demap(q, nb, w):
    if nb == 1:
        L = [-q.real]
    else:
        nrm = {2: 2, 4: 10, 6: 42}[nb] ** .5
        L = []
        for a in (q.real * nrm, q.imag * nrm):
            L.append(-a)
            if nb == 4:
                L.append(np.abs(a) - 2)
            if nb == 6:
                L += [np.abs(a) - 4, np.abs(np.abs(a) - 4) - 2]
    return (np.array(L) * w).T.ravel()


def _descramble(b):
    st = 0
    out = np.empty(len(b), np.uint8)
    # first 7 bits reveal the state (service field starts with zeros)
    s = [int(x) for x in b[:7]]
    out[:7] = 0
    for i in range(7, len(b)):
        f = s[-7] ^ s[-4]
        out[i] = b[i] ^ f
        s.append(f)
    return out


def _fcs_ok(p):
    return len(p) >= 14 and zlib.crc32(p[:-4]).to_bytes(4, "little") == p[-4:]


def ofdm_frames(y, clk=20e6, maxn=40):
    """y sampled at clk (20, 10 or 5 MS/s)."""
    out = []
    n = len(y)
    if n < 500:
        return out
    m = 1 << int(np.ceil(np.log2(n + 64)))
    c = np.fft.ifft(np.fft.fft(y, m) * np.conj(np.fft.fft(LTF_T, m)))[:n - 63]
    e = np.r_[0, np.cumsum(np.abs(y) ** 2)]
    r = np.abs(c) / np.sqrt((e[64:] - e[:-64]) * 64 + 1e-12)
    rr = np.minimum(r[:-64], r[64:])
    i, tries = 0, 0
    cand = np.flatnonzero(rr > 0.5)
    last = -1000
    for i in cand:
        if i < last or tries >= maxn:
            continue
        j = i + int(np.argmax(rr[i:i + 90]))     # skip the half-height peak from the guard interval
        last = j + 200
        tries += 1
        f = _ofdm_one(y, j, clk)
        if f:
            out.append(f)
            last = j + f["samples"]
    return out


def _ofdm_one(y, j, clk):
    a, b = y[j:j + 64], y[j + 64:j + 128]
    cfo = np.angle(np.vdot(a, b)) / 64
    z = y[j:] * np.exp(-1j * cfo * np.arange(len(y) - j))
    sh = 4
    ph = np.exp(2j * np.pi * np.arange(64) * sh / 64)
    ph = np.exp(2j * np.pi * np.fft.fftfreq(64, 1 / 64) * sh / 64)
    L = (np.fft.fft(z[64 - sh:128 - sh]) + np.roll(np.fft.fft(np.roll(z[0:64], sh)), 0)) * ph / 2
    H = np.zeros(64, complex)
    H[LSTS % 64] = L[LSTS % 64] / _L

    def sym(k):
        st = 128 + 80 * k + 16 - sh
        s = z[st:st + 64]
        if len(s) < 64:
            return None
        F = np.fft.fft(s) * ph
        pol = PSEQ[k % 127]
        pr = np.array([1, 1, 1, -1]) * pol
        pe = np.sum(F[PIL % 64] * np.conj(H[PIL % 64]) * pr)
        rot = np.exp(-1j * np.angle(pe))
        h = H[DATA % 64]
        w = np.abs(h) ** 2
        return F[DATA % 64] * rot * np.conj(h) / (w + 1e-12), w
    s0 = sym(0)
    if s0 is None:
        return None
    w = s0[1] / (s0[1].mean() + 1e-12)
    soft = _demap(s0[0], 1, w)[_deint(48, 1)]
    if (w < .1).sum() >= 4:                           # part of the channel is outside the view: the header is known to end in zeros, so use that
        soft = np.r_[soft, np.full(16, 4.)]
    sg = viterbi(soft)[:24]
    if sg[:18].sum() % 2 or sg[4] or sg[18:].any():
        return None
    rate = int("".join(map(str, sg[:4])), 2)
    ln = int(sum(int(sg[5 + i]) << i for i in range(12)))
    if rate not in RATES or ln < 14 or ln > 4095:
        return None
    mbps, nb, cr = RATES[rate]
    ncb = 48 * nb
    ndb = {"1/2": ncb // 2, "2/3": ncb * 2 // 3, "3/4": ncb * 3 // 4}[cr]
    ns = -(-(16 + 8 * ln + 6) // ndb)
    if 128 + 80 * (ns + 1) > len(z) + 8:
        return None
    if rate == 0b1101 and ns > 3:                     # 802.11n/ac hide behind a 6 Mb/s header: skip them early
        for k in (1, 2):
            q = sym(k)
            if q is None or np.sum(q[1] * q[0].imag ** 2) > 2 * np.sum(q[1] * q[0].real ** 2):
                return None
    di = _deint(ncb, nb)
    L = []
    for k in range(1, ns + 1):
        q = sym(k)
        if q is None:
            return None
        L.append(_demap(q[0], nb, w)[di])
    L = np.concatenate(L)
    pu = np.resize(np.array(_PUN[cr], bool), 2 * ns * ndb)
    full = np.zeros(2 * ns * ndb)
    full[pu] = L[:pu.sum()]
    bits = _descramble(viterbi(full))
    by = np.packbits(bits[16:16 + 8 * ln], bitorder="little").tobytes()
    if not _fcs_ok(by):
        return None
    return {"psdu": by, "phy": f"OFDM {mbps * clk / 20e6:g} Mb/s", "samples": 128 + 80 * (ns + 1), "start": j / clk}


# ---------------------------------------------------------------- DSSS
BARK = np.array([1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1.])


def _dsss_descr(b):
    x = np.r_[np.zeros(7, np.uint8), b]
    return x[7:] ^ x[3:-4] ^ x[:-7]


def dsss_frames(y):
    """y at 22 MS/s"""
    k = np.repeat(BARK, 2)
    c = np.convolve(y, k[::-1], "valid")
    n = len(c) // 22
    if n < 200:
        return []
    M = np.abs(c[:n * 22]).reshape(n, 22)
    out = []
    # the timing phase is estimated over blocks so several frames per burst are fine
    o = int(np.argmax((M ** 2).sum(0)))
    s = c[o::22]
    d = s[1:] * np.conj(s[:-1])
    ph = np.angle(np.mean(d ** 2)) / 2
    for flip in (0, np.pi):
        dd = d * np.exp(-1j * (ph + flip))
        b = _dsss_descr((dd.real < 0).astype(np.uint8))
        sfd = np.array([(0xF3A0 >> i) & 1 for i in range(16)], np.uint8)
        hit = np.flatnonzero(np.convolve(2. * b - 1, (2. * sfd - 1)[::-1], "valid") >= 15.5)
        for h in hit:
            hd = b[h + 16:h + 64]
            if len(hd) < 48:
                continue
            H = np.packbits(hd, bitorder="little")
            crc = 0xFFFF
            for x in hd[:32]:
                f = (crc >> 15) ^ int(x)
                crc = ((crc << 1) & 0xFFFF) ^ (0x1021 if f else 0)
            if (crc ^ 0xFFFF) != int("".join(map(str, hd[32:])), 2):
                continue
            us = int(H[2]) | int(H[3]) << 8
            st = h + 64
            if H[0] == 10:
                bits = b[st:st + us]
            elif H[0] == 20:
                q = dd[st:st + us]
                a = np.round(np.angle(q) / (np.pi / 2)).astype(int) % 4
                raw = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.uint8)
                raw = np.array([[0, 0], [0, 1], [1, 1], [1, 0]], np.uint8)[a].ravel()
                prev = (dd.real < 0).astype(np.uint8)[st - 7:st]
                bits = _dsss_descr(np.r_[prev, raw])[7:]
            else:
                continue
            by = np.packbits(bits[:len(bits) // 8 * 8], bitorder="little").tobytes()
            if _fcs_ok(by):
                out.append({"psdu": by, "phy": f"DSSS {H[0] // 10} Mb/s", "start": (h - 128) / 1e6})
        if out:
            break
    return out


# ---------------------------------------------------------------- MAC
_SUB = {(0, 0): "assoc req", (0, 1): "assoc resp", (0, 4): "probe req", (0, 5): "probe resp", (0, 8): "beacon",
        (0, 10): "disassoc", (0, 11): "auth", (0, 12): "deauth", (0, 13): "action",
        (1, 8): "block ack req", (1, 9): "block ack", (1, 10): "PS-poll", (1, 11): "RTS", (1, 12): "CTS", (1, 13): "ACK"}
mac = lambda b: ":".join(f"{x:02x}" for x in b)


def parse_elements(p):
    """network name, channel and any Remote ID or DroneID from the tail of a beacon"""
    d, i = {}, 0
    while i + 2 <= len(p):
        e, n = p[i], p[i + 1]
        v = p[i + 2:i + 2 + n]
        if e == 0:
            d["ssid"] = v.decode("utf8", "replace").strip("\0") or "(hidden)"
        if e == 3 and n and v:
            d["channel"] = v[0]
        if e == 221 and "remote_id" not in d:
            r = remoteid.from_ie(v)
            if r:
                d["remote_id"] = r
        i += 2 + n
    return d


def parse_mac(p):
    t, st = (p[0] >> 2) & 3, p[0] >> 4
    d = {"frame": _SUB.get((t, st), {0: "mgmt", 1: "control", 2: "data", 3: "ext"}[t]), "rx": mac(p[4:10])}
    if len(p) >= 20 and not (t == 1 and st in (12, 13)):
        d["tx"] = mac(p[10:16])
    rid = None
    if t != 1 and len(p) >= 28:
        d["bssid"] = mac(p[16:22])
    if t == 0 and st in (5, 8):
        d.update(parse_elements(p[36:-4]))
    if t == 0 and st == 13:
        rid = remoteid.from_nan(p[24:-4])
    if rid:
        d["remote_id"] = rid
    return d


def decode_burst(x, fs, f_offset, bw):
    """try the formats that fit the measured bandwidth"""
    fr = []
    if bw > 12e6:
        fr = ofdm_frames(extract(x, fs, f_offset, 19e6, 20e6))
    elif bw > 6e6:
        fr = ofdm_frames(extract(x, fs, f_offset, 9.5e6, 10e6), 10e6)
    elif bw > 3e6:
        fr = ofdm_frames(extract(x, fs, f_offset, 4.75e6, 5e6), 5e6)
    if not fr and bw > 5e6 and len(x) / fs > 250e-6:
        fr = dsss_frames(extract(x, fs, f_offset, 20e6, 22e6))
    return [{**parse_mac(f["psdu"]), "phy": f["phy"], "t": f["start"]} for f in fr]
