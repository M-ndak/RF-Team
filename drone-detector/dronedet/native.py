"""Loads the C++ signal core (native/dronecore.cpp). Without it the slower Python version is used."""
import ctypes as C
import os
import platform
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VERSION = 2


def _name():
    m = platform.machine().lower()
    m = {"amd64": "x64", "x86_64": "x64", "aarch64": "arm64", "arm64": "arm64"}.get(m, m)
    return f"dronecore-{m}." + {"Windows": "dll", "Darwin": "dylib"}.get(platform.system(), "so")


class Pattern(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("scs", "ratio", "base", "bw_min", "bw_max")]


class Scan(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("pattern", "bw", "rate", "step", "symbols")]


class Config(C.Structure):
    _fields_ = [(n, C.c_double) for n in (
        "fs", "fc", "half", "nfft", "snr_db", "dyn_db", "min_burst_us", "max_burst_us", "min_bw", "dc_notch", "max_bursts", "rho_min", "margin", "ev_min",
        "min_symbols", "scan_on", "scan_ev", "scan_rho", "scan_margin", "deep_on", "deep_z", "deep_step", "did_on", "did_min", "skip_s", "threads")]


BURST = ("t", "dur", "f", "bw", "snr", "fill", "us", "cv", "papr", "kurt", "flat", "fdev", "rho", "ctrl", "ev", "fp", "a", "b")
HIT = ("kind", "t", "dur", "f", "bw", "rho", "ctrl", "ev", "fp")
lib, error = None, ""
if not os.environ.get("DRONEDET_PYTHON"):
    try:
        lib = C.CDLL(os.path.join(HERE, _name()))
        if lib.dc_version() != VERSION:
            lib, error = None, "the compiled core is from another version"
    except OSError as x:
        error = str(x)
if lib:
    P = C.c_void_p
    lib.dc_floor.argtypes = [P, C.c_int64, C.c_double, C.c_double, C.c_int, C.c_double, C.c_double, P, C.c_int]
    lib.dc_process.argtypes = [P, C.c_int64, P, P, C.c_int, P, C.c_int, P, C.c_int, P, P, C.c_int, P, P, C.c_int, P, P, C.c_int, C.c_int]
    lib.dc_viterbi.argtypes = [P, C.c_int, P]
    lib.dc_viterbi.restype = None

# channel scans: pattern, bandwidth, sample rate, channel spacing, symbols averaged
SCANS = [(0, 1.6e6, 1.92e6, 1.0e6, 6), (1, 1.36e6, 1.4e6, 1.0e6, 8), (0, 5.6e6, 7.68e6, 5e6, 12), (1, 5.0e6, 5.6e6, 5e6, 10), (2, 4.4e6, 5.0e6, 2.5e6, 8), (3, 1.6e6, 1.92e6, 1.0e6, 1)]


def ptr(a):
    return a.ctypes.data_as(C.c_void_p)


def floor(x, fs, half, nfft, pct, gain):
    out = np.empty(nfft + 2, np.float32)
    n = lib.dc_floor(ptr(x), len(x), fs, half, nfft, pct, gain, ptr(out), len(out))
    return out[:n].copy()


def process(x, fs, fc, half, nfft, p, fl, fps, skip_s, want_image, cols, rows, threads, channels):
    """returns (bursts, hits, image); bursts and hits are lists of dicts"""
    x = np.ascontiguousarray(x, np.complex64)
    names = [f[0] for f in fps]
    pat = (Pattern * max(1, len(fps)))(*[Pattern(f[2], f[3], f[4], f[5], f[6]) for f in fps])
    order = ["ocusync", "lightbridge", "wifi5", "ocusync2"]
    sc = [Scan(names.index(order[s[0]]), *s[1:]) for s in SCANS if order[s[0]] in names]
    sc = (Scan * max(1, len(sc)))(*sc)
    ns = sum(order[s[0]] in names for s in SCANS)
    c = Config(fs, fc, half, nfft, p.snr_db, p.dyn_range_db, p.min_burst_us, p.max_burst_us, p.min_bw_mhz * 1e6, p.dc_notch_khz * 1e3, p.max_bursts, p.cp_min_rho,
               p.cp_margin, p.cp_min_evidence, p.min_symbols, p.scan, p.scan_min_evidence, p.scan_min_rho, p.scan_margin, p.deep_scan and "ocusync" in names,
               p.deep_min_z, p.deep_step_mhz * 1e6, p.dec_droneid and p.droneid_search, p.droneid_search_min, skip_s, threads)
    B, H = np.empty((5000, len(BURST))), np.empty((5000, len(HIT)))
    nb, nh = C.c_int(), C.c_int()
    img = np.empty((cols, rows), np.float32) if want_image else None
    ch = np.array(channels, float)
    fl = np.ascontiguousarray(fl, np.float32)
    if lib.dc_process(ptr(x), len(x), C.byref(c), pat, len(fps), sc, ns, ptr(ch), len(ch), ptr(fl), ptr(B), len(B), C.byref(nb), ptr(H), len(H), C.byref(nh),
                      ptr(img) if want_image else None, cols, rows):
        raise RuntimeError("the C++ core failed on this block")
    bs = [dict(zip(BURST, r)) for r in B[:nb.value].tolist()]
    hs = [dict(zip(HIT, r)) for r in H[:nh.value].tolist()]
    for b in bs + hs:
        i = int(b["fp"])
        b["fp"] = names[i] if 0 <= i < len(names) else None
    return bs, hs, img


def viterbi(llr):
    llr = np.ascontiguousarray(llr, np.float32)
    n = len(llr) // 2
    out = np.empty(n, np.uint8)
    lib.dc_viterbi(ptr(llr), n, ptr(out))
    return out
