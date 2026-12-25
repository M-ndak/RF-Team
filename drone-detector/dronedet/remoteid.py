"""ASTM F3411 / ASD-STAN Remote ID messages, plus the older DJI Wi-Fi DroneID beacon element."""
import re
import struct
from . import droneid

ODID_OUI = bytes.fromhex("fa0bbc")
DJI_OUI = bytes.fromhex("263712")
FR_OUI = bytes.fromhex("6a5c35")
NAN_SVC = bytes.fromhex("8869199d9209")
UA = ["None", "Aeroplane", "Multirotor", "Gyroplane", "VTOL", "Ornithopter", "Glider", "Kite", "Free balloon",
      "Captive balloon", "Airship", "Parachute", "Rocket", "Tethered", "Obstacle", "Other"]


def _s(b):
    return re.sub(r"[^\x20-\x7e]", "", b.split(b"\0")[0].decode("latin1"))


def message(m):
    """decode one 25-byte message (or a pack) into a dict"""
    if len(m) < 25 and (not m or m[0] >> 4 != 15):
        return {}
    t = m[0] >> 4
    if t == 15:
        out = {}
        if len(m) >= 3 and m[1] == 25 and 0 < m[2] <= 9:
            for i in range(m[2]):
                out.update(message(m[3 + 25 * i:28 + 25 * i]))
        return out
    if (m[0] & 15) > 2:
        return {}
    if t == 0:
        return {"id_type": m[1] >> 4, "ua_type": UA[m[1] & 15], "serial": _s(m[2:22])}
    if t == 1:
        lat, lon, ap, ag, h = struct.unpack("<iiHHH", m[5:19])
        alt = lambda v: None if v == 0 else v * 0.5 - 1000
        sp = m[3] * 0.25 if not m[1] & 1 else m[3] * 0.75 + 63.75
        up = struct.unpack("b", m[4:5])[0]
        o = {"state": ("undeclared", "on the ground", "in the air", "emergency", "Remote ID failure")[min(m[1] >> 4, 4)], "speed_ms": sp if m[3] != 255 else None,
             "course": m[2] + (180 if m[1] & 2 else 0) if m[2] <= 180 else None, "v_up": up * 0.5 if up != 63 else None, "altitude_m": alt(ag), "height_m": alt(h)}
        return {**o, "lat": lat / 1e7, "lon": lon / 1e7} if lat or lon else o
    if t == 3:
        return {"description": _s(m[2:25])}
    if t == 4:
        la, lo = struct.unpack("<ii", m[2:10])
        return {"pilot_lat": la / 1e7, "pilot_lon": lo / 1e7} if la or lo else {}
    if t == 5:
        return {"operator_id": _s(m[2:22])}
    return {}


def _wrap(m, via):
    d = message(m)
    return {"type": "Remote ID", "via": via, **d} if d else None


def from_ie(body):
    """vendor specific element body (after id/len)"""
    if body[:4] == ODID_OUI + b"\x0d":
        return _wrap(body[5:], "Wi-Fi beacon")
    if body[:3] == DJI_OUI:
        t = droneid.telemetry(body[7], body[8:]) if len(body) > 8 and body[6] == 0x10 else None
        if t:
            return {"type": "DJI Wi-Fi DroneID", "via": "Wi-Fi beacon", **t}
        sn = re.findall(rb"[0-9A-Z]{10,20}", body[3:])
        return {"type": "DJI Wi-Fi DroneID", "via": "Wi-Fi beacon", "serial": sn[0].decode() if sn else "",
                "raw": body[3:].hex()}
    if body[:4] == FR_OUI + b"\x01":
        return french(body[4:])
    return None


def french(b):
    """the French government's beacon, from before the European standard: type, length, value; big endian"""
    d, i = {}, 0
    names = {4: "lat", 5: "lon", 6: "altitude_m", 7: "height_m", 8: "home_lat", 9: "home_lon", 10: "speed_ms", 11: "heading"}
    while i + 2 <= len(b) and i + 2 + b[i + 1] <= len(b):
        t, v = b[i], b[i + 2:i + 2 + b[i + 1]]
        if t in (2, 3):
            d["serial"] = _s(v)
        elif t in names and v:
            x = int.from_bytes(v, "big", signed=t not in (10, 11))
            d[names[t]] = x / 1e5 if t in (4, 5, 8, 9) else x
        i += 2 + b[i + 1]
    return {"type": "Remote ID", "via": "French Wi-Fi beacon", **d} if "lat" in d or "serial" in d else None


def from_nan(body):
    i = body.find(NAN_SVC)
    if i < 0:
        return None
    for j in range(i + 6, min(i + 16, len(body) - 3)):
        if body[j] >> 4 == 15 and body[j + 1] == 25 and 0 < body[j + 2] <= 9:
            return _wrap(body[j:], "Wi-Fi NAN")
    return None


def from_ble_ad(ad):
    i = 0
    while i + 1 < len(ad):
        n = ad[i]
        if n == 0 or i + 1 + n > len(ad):
            break
        if ad[i + 1] == 0x16 and ad[i + 2:i + 5] == b"\xfa\xff\x0d":
            return _wrap(ad[i + 6:i + 1 + n], "Bluetooth 4")
        i += n + 1
    return None
