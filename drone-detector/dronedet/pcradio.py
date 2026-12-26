"""The other radios of this computer. They listen all the time, while the Pluto has to step through the band.

WifiCard   the computer's own Wi-Fi: reads the beacons of every network in range, with the Remote ID and DroneID they may hold (Windows)
Bluetooth  the computer's own Bluetooth: reads every advertisement, Long Range too if the adapter supports it
Esp32      a small ESP32 board on USB that listens on one Wi-Fi channel without a break (sketch in esp32/wifi_listener)

Each one runs in its own thread and hands over frames in the same form as the Pluto decoders. A radio that isn't there is
reported in `status` and does not stop the others."""
import ctypes
import os
import re
import threading
import time
import numpy as np
from . import live, remoteid
from .ble import printable
from .wifi import _fcs_ok, mac, parse_elements, parse_mac


class Radio:
    name = ""

    def __init__(self):
        self.q, self.lock, self.state, self.count, self.halt, self.th = [], threading.Lock(), "starting", 0, False, None

    def start(self):
        self.th = threading.Thread(target=self._work, daemon=True)
        self.th.start()

    def _work(self):
        try:
            self.listen()
        except Exception as x:
            self.state = f"off: {x}"

    def put(self, f):
        with self.lock:
            self.count += 1
            if len(self.q) < 2000:
                self.q.append(f)

    def take(self):
        with self.lock:
            q, self.q = self.q, []
        return q

    def stop(self):
        self.halt = True


# ------------------------------------------------------------------ Windows Wi-Fi
class GUID(ctypes.Structure):
    _fields_ = [("a", ctypes.c_uint32), ("b", ctypes.c_uint16), ("c", ctypes.c_uint16), ("d", ctypes.c_ubyte * 8)]


class Interface(ctypes.Structure):
    _fields_ = [("guid", GUID), ("text", ctypes.c_wchar * 256), ("state", ctypes.c_uint32)]


class Interfaces(ctypes.Structure):
    _fields_ = [("n", ctypes.c_uint32), ("index", ctypes.c_uint32), ("item", Interface * 1)]


class Ssid(ctypes.Structure):
    _fields_ = [("n", ctypes.c_uint32), ("b", ctypes.c_ubyte * 32)]


class Rates(ctypes.Structure):
    _fields_ = [("n", ctypes.c_uint32), ("v", ctypes.c_uint16 * 126)]


class Bss(ctypes.Structure):                          # WLAN_BSS_ENTRY
    _fields_ = [("ssid", Ssid), ("phy_id", ctypes.c_uint32), ("bssid", ctypes.c_ubyte * 6), ("bss_type", ctypes.c_uint32), ("phy_type", ctypes.c_uint32),
                ("rssi", ctypes.c_int32), ("quality", ctypes.c_uint32), ("in_reg", ctypes.c_ubyte), ("interval", ctypes.c_uint16), ("timestamp", ctypes.c_uint64),
                ("host_time", ctypes.c_uint64), ("capability", ctypes.c_uint16), ("freq_khz", ctypes.c_uint32), ("rates", Rates),
                ("ie_offset", ctypes.c_uint32), ("ie_size", ctypes.c_uint32)]


class BssList(ctypes.Structure):
    _fields_ = [("total", ctypes.c_uint32), ("n", ctypes.c_uint32), ("item", Bss * 1)]


def read_bss_list(addr):
    """frames from the WLAN_BSS_LIST at this address, each with the time stamp of the beacon"""
    n, base, out = BssList.from_address(addr).n, addr + BssList.item.offset, []
    for i in range(n):
        a = base + i * ctypes.sizeof(Bss)
        e = Bss.from_address(a)
        if not 2.4e6 <= e.freq_khz <= 2.5e6:                      # 5 GHz networks aren't this detector's band
            continue
        f = {"frame": "beacon", "tx": mac(bytes(e.bssid)), "phy": "Wi-Fi card", "freq": e.freq_khz * 1e3, "rssi": e.rssi,
             **parse_elements(ctypes.string_at(a + e.ie_offset, e.ie_size))}
        out.append((f["tx"], e.timestamp, f))
    return out


class WifiCard(Radio):
    name = "Computer's Wi-Fi"

    def listen(self):
        if os.name != "nt":
            raise RuntimeError("only on Windows")
        W = ctypes.WinDLL("wlanapi.dll")
        P, U = ctypes.c_void_p, ctypes.c_uint32
        W.WlanOpenHandle.argtypes = [U, P, P, P]
        W.WlanEnumInterfaces.argtypes = [P, P, P]
        W.WlanScan.argtypes = [P, P, P, P, P]
        W.WlanGetNetworkBssList.argtypes = [P, P, P, U, ctypes.c_int, P, P]
        W.WlanFreeMemory.argtypes, W.WlanFreeMemory.restype = [P], None
        W.WlanCloseHandle.argtypes = [P, P]
        h, ver, li = P(), U(), P()
        r = W.WlanOpenHandle(2, None, ctypes.byref(ver), ctypes.byref(h))
        if r:
            raise RuntimeError("the Windows Wi-Fi service is off. This computer may have no Wi-Fi" if r == 1062 else f"no Wi-Fi service (Windows error {r})")
        try:
            r = W.WlanEnumInterfaces(h, None, ctypes.byref(li))
            n = Interfaces.from_address(li.value).n if not r and li.value else 0
            guids = [Interface.from_address(li.value + Interfaces.item.offset + i * ctypes.sizeof(Interface)).guid for i in range(n)]
            guids = [GUID.from_buffer_copy(g) for g in guids]
            if li.value:
                W.WlanFreeMemory(li)
            if not guids:
                raise RuntimeError("no Wi-Fi adapter found")
            seen, next_scan = {}, 0.
            while not self.halt:
                if time.time() >= next_scan:                      # ask for a fresh look now and then; Windows takes up to 4 s for one
                    for g in guids:
                        W.WlanScan(h, ctypes.byref(g), None, None, None)
                    next_scan = time.time() + 5
                for g in guids:
                    p = P()
                    r = W.WlanGetNetworkBssList(h, ctypes.byref(g), None, 3, 0, None, ctypes.byref(p))
                    if r == 5:
                        raise RuntimeError("Windows blocks it: turn on Settings > Privacy & security > Location, and let desktop apps use it")
                    if r or not p.value:
                        continue
                    try:
                        for tx, ts, f in read_bss_list(p.value):
                            if seen.get(tx) != ts:                # a beacon not seen before
                                seen[tx] = ts
                                self.put(f)
                    finally:
                        W.WlanFreeMemory(p)
                self.state = "listening"
                time.sleep(1)
        finally:
            W.WlanCloseHandle(h, None)


# ------------------------------------------------------------------ Bluetooth through bleak
def advert_frame(address, name, rssi, service_data, maker_data=None):
    ad = service_data.get("0000fffa-0000-1000-8000-00805f9b34fb")
    f = {"frame": "advertisement", "tx": address.lower().replace("-", ":"), "phy": "BLE, computer", "freq": 2402e6, "rssi": rssi}
    f["random_addr"] = bool(int(f["tx"][:2], 16) & 0xC0 == 0xC0) if re.match(r"[0-9a-f]{2}:", f["tx"]) else True
    if name:
        f["model"] = printable(name)
    if ad and ad[:1] == b"\x0d":
        r = remoteid._wrap(bytes(ad[2:]), "Bluetooth")
        if r:
            f["remote_id"] = r
    return f


class Bluetooth(Radio):
    name = "Computer's Bluetooth"

    def listen(self):
        import asyncio
        try:
            from bleak import BleakScanner
        except ImportError as x:
            raise RuntimeError("the bleak package is missing. Start run_app.bat again with an internet connection") from x

        def heard(d, a):
            self.put(advert_frame(d.address, a.local_name, a.rssi, a.service_data))

        async def work():
            async with BleakScanner(heard, scanning_mode="passive" if os.name == "nt" else "active"):
                t = time.time()                                   # Windows gives no error when there is no adapter, so silence is the only sign
                while not self.halt:
                    self.state = "listening" if self.count else "starting" if time.time() - t < 10 else "nothing heard. Does this computer have Bluetooth, and is it on?"
                    await asyncio.sleep(.2)
        asyncio.run(work())


# ------------------------------------------------------------------ ESP32 on USB
def esp32_line(s):
    """'W,channel,rssi,hex of the frame with its checksum' from the sketch"""
    p = s.strip().split(",")
    if len(p) != 4 or p[0] != "W":
        return None
    try:
        b, ch, rssi = bytes.fromhex(p[3]), int(p[1]), int(p[2])
    except ValueError:
        return None
    if len(b) < 14 or not 1 <= ch <= 14 or not _fcs_ok(b):         # the checksum also catches bytes lost on the cable
        return None
    return {**parse_mac(b), "phy": "ESP32", "freq": 2407e6 + 5e6 * ch, "rssi": rssi}


def serial_ports():
    try:
        from serial.tools import list_ports
        return [(p.device, p.description or p.device) for p in list_ports.comports()]
    except ImportError:
        return []


class Esp32(Radio):
    name = "ESP32"

    def __init__(self, port):
        super().__init__()
        self.port = port

    def listen(self):
        try:
            import serial
        except ImportError as x:
            raise RuntimeError("the pyserial package is missing. Start run_app.bat again with an internet connection") from x
        with serial.Serial(self.port, 921600, timeout=.5) as s:
            self.state, last = "connected, nothing heard yet", time.time()
            while not self.halt:
                f = esp32_line(s.readline().decode("ascii", "ignore"))
                if f:
                    self.state, last = "listening", time.time()
                    self.put(f)
                elif time.time() - last > 10:
                    self.state = "connected, but nothing arrives. Is wifi_listener on the board?"


class Radios:
    """all of them together"""

    def __init__(self, wifi=False, bluetooth=False, esp32=""):
        self.r = ([WifiCard()] if wifi else []) + ([Bluetooth()] if bluetooth else []) + ([Esp32(esp32)] if esp32 else [])

    def __bool__(self):
        return bool(self.r)

    def start(self):
        for r in self.r:
            r.start()

    def stop(self):
        for r in self.r:
            r.stop()

    def take(self):
        return [f for r in self.r for f in r.take()]

    @property
    def status(self):
        return [{"name": r.name, "state": r.state, "frames": r.count} for r in self.r]


class NoPluto(live.LiveSource):
    """a live run without a Pluto: only what the computer's own radios read"""

    def __init__(self, dwell=.25):
        super().__init__([2437e6], 20e6, dwell)
        self.lo, self.hi, self.empty = 2400e6, 2484e6, True

    def blocks(self, size=0, start=0, stop=None):
        n, i = int(self.dwell * self.fs), 0
        while True:
            time.sleep(self.dwell)
            i += n
            yield i, np.zeros(16, np.complex64)
