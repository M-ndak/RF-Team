"""Read IQ recordings: DroneDetect .dat, NIST .h5, int8/int16/float32 raw files, SigMF, and members of a .zip
(including a .zip that is still downloading) without unpacking them."""
import json
import os
import re
import struct
import zipfile
import zlib
import numpy as np

EXT = {".dat": "cf32", ".cf32": "cf32", ".fc32": "cf32", ".cfile": "cf32", ".complex": "cf32", ".cs16": "cs16", ".sc16": "cs16",
       ".iq": "cs16", ".bin": "cs16", ".cs8": "cs8", ".cu8": "cu8", ".sigmf-data": "cf32", ".float32": "cf32"}
DT = {"cf32": ("<f4", 1.0), "cs16": ("<i2", 32768.0), "cs8": ("i1", 128.0), "cu8": ("u1", 128.0)}
MODELS = {"AIR": "DJI Air 2S", "DIS": "Parrot Disco", "INS": "DJI Inspire 2", "MIN": "DJI Mavic Mini", "MA1": "DJI Mavic Pro",
          "MP1": "DJI Mavic Pro", "MAV": "DJI Mavic 2 Pro", "MP2": "DJI Mavic 2 Pro", "PHA": "DJI Phantom 4"}
INTF = {"00": "clean", "01": "Bluetooth", "10": "Wi-Fi", "11": "Wi-Fi + Bluetooth"}
MODE = {"00": "on", "01": "hovering", "10": "flying"}


# what each DroneDetect drone can be expected to send, shown next to "not decoded"
_WIFI = "This drone has no Wi-Fi link, so it sends no MAC address"
_OCU = "Sent about every 0.6 s on changing channels, so short recordings often miss it"
_LB = "This drone's Lightbridge link has no DroneID format that this decoder can read"
_RID = "None heard. These recordings are from about 2021, before most drones sent Remote ID"
EXPECT = {"DJI Air 2S": (_OCU, _WIFI), "DJI Mavic Pro": (_OCU, _WIFI), "DJI Mavic 2 Pro": (_OCU, _WIFI), "DJI Inspire 2": (_LB, _WIFI), "DJI Phantom 4": (_LB, _WIFI),
          "DJI Mavic Mini": ("Sent inside its Wi-Fi link in a form that hasn't been seen in a recording yet", "Expected: it uses a Wi-Fi link"),
          "Parrot Disco": ("Not a DJI drone, so it has no DroneID", "Expected: it uses a Wi-Fi link")}


# RFUAV (arXiv 2503.09033): 100 MS/s, float32 IQ, one folder per model with an XML file beside the data.
# Centre frequencies from the paper's table, used when the XML is missing.
RFUAV_FC = {"DJI MINI4 PRO": 2450e6, "DJI MINI3": 2470e6, "DJI MAVIC3 PRO": 5800e6, "DJI AVATA2": 5770e6, "DJI FPV COMBO": 5760e6}


def rfuav_model(name):
    m = re.search(r"(?:^|/)RFUAV/([^/]+)/", name.replace("\\", "/"), re.I)
    return m[1] if m else None


def rfuav_xml(path):
    """(sample rate, centre frequency) from the XML beside a recording, in Hz; None where it says nothing usable"""
    d = os.path.dirname(path)
    c = [os.path.splitext(path)[0] + ".xml"]
    try:
        c += sorted(os.path.join(d, n) for n in os.listdir(d) if n.lower().endswith(".xml"))
    except OSError:
        pass
    for p in c:
        try:
            t = open(p, encoding="utf8", errors="replace").read(200000)
        except OSError:
            continue
        o = []
        for tag, lo, hi in (("SampleRate", 1e6, 1e9), ("CenterFrequency", 3e8, 7e9)):
            m = re.search(tag + r"[^>]*>\s*([\d.eE+]+)\s*([kMG]?)", t, re.I)
            v = None
            if m:
                try:
                    v = float(m[1]) * {"k": 1e3, "K": 1e3, "M": 1e6, "G": 1e9}.get(m[2], 1)
                    v = next((v * k for k in (1, 1e3, 1e6, 1e9) if lo <= v * k <= hi), None)      # some files give MHz or GHz
                except ValueError:
                    v = None
            o.append(v)
        return tuple(o)
    return None, None


def is_float(path):
    """float32 IQ or 16-bit integers? Integers read as floats give absurd sizes."""
    with open(path, "rb") as f:
        f.seek(min(os.path.getsize(path) // 2, 1 << 20) // 8 * 8)
        a = np.frombuffer(f.read(1 << 15), "<f4")
    a = np.abs(a[a != 0])
    return bool(len(a)) and bool(np.isfinite(a).all()) and float(np.log10(a.max() / np.median(a) + 1e-30)) < 6 and 1e-12 < float(a.max()) < 1e7


def expect(drone, dset=""):
    a = EXPECT.get(drone, ("", ""))
    return {"droneid": a[0], "mac": a[1], "remoteid": _RID if dset == "DroneDetect" else "", "rc": "This drone uses its own link, not a hobby remote" if drone in EXPECT else ""}


def zip_entries(path):
    """[(name, data offset, compressed, size, method, complete)] from local headers, so partial downloads work"""
    try:
        with zipfile.ZipFile(path) as z:
            return [(i.filename, None, i.compress_size, i.file_size, i.compress_type, True) for i in z.infolist() if i.file_size]
    except (zipfile.BadZipFile, OSError):
        pass
    out, off, sz = [], 0, os.path.getsize(path)
    with open(path, "rb") as f:
        while off + 30 < sz:
            f.seek(off)
            h = f.read(30)
            if h[:4] != b"PK\x03\x04":
                break
            _, fl, m, _, _, _, cs, us, nl, xl = struct.unpack("<HHHHHIIIHH", h[4:])
            n, x, j = f.read(nl).decode("utf8", "replace"), f.read(xl), 0
            while j + 4 <= len(x):
                a, l = struct.unpack("<HH", x[j:j + 4])
                if a == 1:
                    q, k = struct.unpack("<%dQ" % (l // 8), x[j + 4:j + 4 + l // 8 * 8]), 0
                    if us == 0xFFFFFFFF:
                        us, k = q[k], k + 1
                    if cs == 0xFFFFFFFF:
                        cs = q[k]
                j += 4 + l
            if fl & 8 and not cs:
                break
            s = off + 30 + nl + xl
            if us:
                out.append((n, s, cs, us, m, s + cs <= sz))
            off = s + cs
    return out


class _Inflate:
    """sequential reader over one member of an incomplete zip"""

    def __init__(self, path, off, cs, method):
        self.f = open(path, "rb")
        self.f.seek(off)
        self.left, self.buf = cs, bytearray()
        self.d = zlib.decompressobj(-15) if method == 8 else None

    def read(self, n):
        while len(self.buf) < n and self.left > 0:
            b = self.f.read(min(self.left, 1 << 20))
            if not b:
                break
            self.left -= len(b)
            self.buf += self.d.decompress(b) if self.d else b
        o = bytes(self.buf[:n])
        del self.buf[:n]
        return o

    def close(self):
        self.f.close()


def label(name):
    """what a recording contains, judged from its name. truth: 1 drone, 0 no drone, None unknown"""
    b = os.path.basename(name.replace("\\", "/"))
    u = name.upper().replace("\\", "/")
    m = re.search(r"(?:^|_)(AIR|DIS|INS|MIN|MA1|MP1|MAV|MP2|PHA)_([01]{2})([01]{2})_(\d\d)", b.upper())
    if m:
        return {"truth": 1, "drone": MODELS[m[1]], "interference": INTF[m[2]], "mode": MODE.get(m[3], m[3]), "set": "DroneDetect"}
    if rfuav_model(name):
        d = rfuav_model(name)
        return {"truth": 1, "drone": d.replace("MINI4 PRO", "Mini 4 Pro").replace("MINI3", "Mini 3") if d.startswith("DJI") else d, "interference": "unknown", "mode": "", "set": "RFUAV"}
    if "NIST" in u or re.search(r"[25]_?4?GHZ_(INDOOR|OUTDOOR|BLUETOOTH)", u):
        s = "Wi-Fi + Bluetooth" if "BLUETOOTH" in u else "Wi-Fi"
        return {"truth": 0, "drone": "none", "interference": s, "mode": "", "set": "NIST"}
    if re.search(r"NO[_-]?DRONE|BACKGROUND|NOISE|MICROWAVE", u):
        return {"truth": 0, "drone": "none", "interference": "unknown", "mode": "", "set": "other"}
    if re.search(r"DJI|MAVIC|PHANTOM|DRONE|PARROT|INSPIRE|MATRICE|MINI2", b.upper()):
        return {"truth": 1, "drone": os.path.splitext(b)[0], "interference": "unknown", "mode": "", "set": "other"}
    return {"truth": None, "drone": "?", "interference": "unknown", "mode": "", "set": "other"}


def splits(ids):
    """"dev": recordings that were looked at while building the detector. "test": reserved, never opened during
    development, so results on them are honest. Fixed on 2026-12-23, before v1.0.0 was tuned."""
    keys = {}
    for i in ids:
        if ".h5#" in i:
            keys.setdefault(i.split("#")[0], []).append(i)
    first = {k for v in keys.values() for k in sorted(v)[:90]}
    # RFUAV: in every folder that holds recordings, the first half of the files (by name) is for development and the
    # rest is reserved. Per folder, so that a model with one folder per video bandwidth is developed and tested on both.
    packs, half = {}, set()
    for i in ids:
        if rfuav_model(i):
            packs.setdefault(os.path.dirname(i.replace("\\", "/")), []).append(i)
    for v in packs.values():
        half.update(sorted(v)[:(len(v) + 1) // 2])
    out = {}
    for i in ids:
        l, u = label(i), i.replace("\\", "/").upper()
        if l["set"] == "NIST":
            out[i] = "dev" if i in first or ".h5#" not in i else "test"
        elif l["set"] == "RFUAV":
            out[i] = "dev" if i in half else "test"
        elif l["set"] == "DroneDetect":
            b = os.path.basename(u)
            seen = b.startswith(("AIR", "DIS")) or re.search(r"_0[01]\.", b) or "TEST_CLIPS" in u or "MSPS" in u
            out[i] = "dev" if l["interference"] == "Bluetooth" and seen and not b.startswith("PHA") else "test"
        else:
            out[i] = "other"
    return out


def guess(name):
    """(fs, fc, passband half-width)"""
    if label(name)["set"] == "DroneDetect":
        g = [60e6, 2437.5e6, 17e6]
    elif label(name)["set"] == "RFUAV":
        return 100e6, RFUAV_FC.get(rfuav_model(name).upper(), 2440e6), 42e6
    elif label(name)["set"] == "NIST":
        g = [30e6, 5825e6 if re.search(r"5GHZ", name.upper()) else 2437e6, 15e6]
    else:
        g = [20e6, 2437e6, 10e6]
    m = re.search(r"([\d.]+) ?MSps", name, re.I)
    if m:
        g[0] = float(m[1]) * 1e6
        g[2] = min(g[2], g[0] / 2) if label(name)["set"] != "other" else g[0] / 2
    m = re.search(r"([\d.]+) ?MHz", name, re.I)
    if m:
        g[1] = float(m[1]) * 1e6
    return tuple(g)


class Source:
    """iterates complex64 blocks. id = path, path!/member (zip) or path#key (h5)"""

    def __init__(self, sid, fs=None, fc=None, half=None, fmt=None):
        self.id = sid
        g = guess(sid)
        path, self.member, self.key = sid, None, None
        if "!/" in sid:
            path, self.member = sid.split("!/", 1)
        elif re.search(r"\.h5#", sid):
            path, self.key = sid.split("#", 1)
        self.path = path
        ext = os.path.splitext(self.member or path)[1].lower()
        self.fmt = fmt or EXT.get(ext, "cs16")
        if rfuav_model(sid) and not self.member:
            r, c = rfuav_xml(path)
            g = (r or g[0], c or g[1], min(42e6, (r or g[0]) * .42))
            self.fmt = fmt or ("cf32" if is_float(path) else "cs16")
        meta = os.path.splitext(path)[0] + ".sigmf-meta"
        if ext == ".sigmf-data" and os.path.exists(meta):
            j = json.load(open(meta))
            t = j["global"].get("core:datatype", "cf32_le")
            self.fmt = fmt or ("cs16" if "ci16" in t else "cs8" if "ci8" in t else "cu8" if "cu8" in t else "cf32")
            g = (j["global"]["core:sample_rate"], j["captures"][0].get("core:frequency", g[1]), j["global"]["core:sample_rate"] / 2)
        if self.key is not None:
            self.fmt = "cs16"
        self.fs, self.fc = float(fs or g[0]), float(fc or g[1])
        self.half = float(half or (g[2] if not fs else min(g[2], self.fs / 2)))
        self.half = min(self.half, self.fs / 2)
        dt, self.scale = DT[self.fmt]
        self.dt = np.dtype(dt)
        self.bps = 2 * self.dt.itemsize
        if self.member:
            e = next(q for q in zip_entries(path) if q[0] == self.member)
            self.entry, size = e, e[3]
        elif self.key is not None:
            import h5py
            with h5py.File(path, "r") as h:
                size = h[self.key].size * 2
        else:
            size = os.path.getsize(path)
        self.n = size // self.bps
        self.duration = self.n / self.fs

    def _open(self):
        if self.member:
            if self.entry[1] is None:
                z = zipfile.ZipFile(self.path)
                return z.open(self.member)
            return _Inflate(self.path, self.entry[1], self.entry[2], self.entry[4])
        return open(self.path, "rb")

    def blocks(self, size, start=0, stop=None):
        """yield (sample index, complex64 block)"""
        stop = min(self.n, stop or self.n)
        if self.key is not None:
            import h5py
            with h5py.File(self.path, "r") as h:
                d = h[self.key]
                for i in range(start, stop, size):
                    yield i, self._cx(np.asarray(d[2 * i:2 * min(i + size, stop)]).ravel())
            return
        f = self._open()
        try:
            skip = start * self.bps
            if self.member:
                while skip > 0:
                    b = f.read(min(skip, 1 << 22))
                    if not b:
                        return
                    skip -= len(b)
            else:
                f.seek(skip)
            for i in range(start, stop, size):
                b = f.read(min(size, stop - i) * self.bps)
                b = b[:len(b) // self.bps * self.bps]
                if not b:
                    return
                yield i, self._cx(np.frombuffer(b, self.dt))
        finally:
            f.close()

    def _cx(self, a):
        a = a.astype(np.float32)
        if self.fmt == "cu8":
            a -= 127.5
        if self.scale != 1:
            a /= self.scale
        return a[:len(a) // 2 * 2].view(np.complex64)


def scan(folder, limit=6000):
    """every playable recording under a folder"""
    out = []
    for r, ds, fs in os.walk(folder):
        ds[:] = [d for d in ds if not d.startswith((".", "_", "$"))]
        for n in sorted(fs):
            p, e = os.path.join(r, n), os.path.splitext(n)[1].lower()
            try:
                if e == ".h5":
                    import h5py
                    with h5py.File(p, "r") as h:
                        out += [f"{p}#{k}" for k in h.keys()]
                elif e == ".zip" or e == ".crdownload":
                    with open(p, "rb") as f:
                        if f.read(4) != b"PK\x03\x04":
                            continue
                    out += [f"{p}!/{q[0]}" for q in zip_entries(p) if q[5] and os.path.splitext(q[0])[1].lower() in EXT]
                elif e in EXT and os.path.getsize(p) > 1000:
                    out.append(p)
            except Exception as x:
                print("skipped", p, x)
            if len(out) >= limit:
                return out
    return out
