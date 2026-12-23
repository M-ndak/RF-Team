"""ASTM F3411 / ASD-STAN Remote ID messages, plus the older DJI Wi-Fi DroneID beacon element."""
import re
import struct

ODID_OUI = bytes.fromhex("fa0bbc")
DJI_OUI = bytes.fromhex("263712")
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
        return {"status": m[1] >> 4, "heading": m[2] + (180 if m[1] & 2 else 0), "speed_ms": sp,
                "lat": lat / 1e7, "lon": lon / 1e7, "altitude_m": alt(ag), "height_m": alt(h)}
    if t == 3:
        return {"description": _s(m[2:25])}
    if t == 4:
        la, lo = struct.unpack("<ii", m[2:10])
        return {"pilot_lat": la / 1e7, "pilot_lon": lo / 1e7}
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
        sn = re.findall(rb"[0-9A-Z]{10,20}", body[3:])
        return {"type": "DJI Wi-Fi DroneID", "via": "Wi-Fi beacon", "serial": sn[0].decode() if sn else "",
                "raw": body[3:].hex()}
    return None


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
