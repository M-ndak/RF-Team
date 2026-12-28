"""Every tunable value, with range and help text. The app builds its controls from this list."""
from dataclasses import dataclass, field

# name, default, min, max, step, group, help
SPEC = [
 ("alarm_min_score", 5.0, 0, 200, 1, "Alarm rule", "Evidence one candidate needs inside the window before it raises an alarm. Raise for fewer false alarms."),
 ("alarm_min_bursts", 2, 1, 50, 1, "Alarm rule", "Matches of the same pattern needed. Until then the signal is listed as possible. A decoded identity or a packet with a valid checksum needs only one."),
 ("pool_n", 3, 1, 50, 1, "Alarm rule", "The matches may be spread over this many windows. Live, it is two passes over the channel plan."),
 ("window_ms", 200, 50, 2000, 50, "Alarm rule", "Decision window. Each window gets one yes/no answer."),
 ("confirm_m", 1, 1, 20, 1, "Alarm rule", "Alarm only if at least M ..."),
 ("confirm_n", 1, 1, 20, 1, "Alarm rule", "... of the last N windows agree."),
 ("hold_n", 5, 0, 50, 1, "Alarm rule", "Keep the alarm on for this many more windows after the last sign of a drone, so it does not flicker between bursts. Live, the hold is two passes over the channel plan."),
 ("id_alarms", True, 0, 1, 1, "Alarm rule", "A decoded DroneID or Remote ID raises an alarm at once."),
 ("rc_alarms", True, 0, 1, 1, "Alarm rule", "A recognised hobby remote raises an alarm. The same remotes also fly model planes and drive cars."),
 ("id_hold_ms", 2000, 0, 20000, 100, "Alarm rule", "Keep the alarm on this long after a decoded ID. DJI repeats DroneID only about every 600 ms, and changes channel."),
 ("mac_alarms", True, 0, 1, 1, "Alarm rule", "A frame from a drone maker's MAC address or network name raises an alarm."),
 ("ble_mac_alarms", True, 0, 1, 1, "Alarm rule", "A Bluetooth advertisement from a drone maker's address raises an alarm, even if the drone is not flying. Put your own devices in known_devices.txt instead of turning this off."),
 ("mac_min_frames", 1, 1, 200, 1, "Alarm rule", "Frames needed over the last N windows. Every frame has passed its checksum, so 1 is enough. A quiet drone sends only about 10 a second."),
 ("hopper_alarms", False, 0, 1, 1, "Alarm rule", "Unknown frequency hoppers raise an alarm. Finds more drone types but causes more false alarms."),
 ("cp_min_rho", 0.4, 0.1, 0.99, 0.01, "Drone fingerprint", "Minimum symbol-pattern match (0-1). Drone bursts measured 0.9 to 0.99, Bluetooth 0.2, Wi-Fi 0.05."),
 ("cp_margin", 0.12, 0, 0.8, 0.01, "Drone fingerprint", "How far the match must beat the same test at deliberately wrong timings."),
 ("fp_ocusync", True, 0, 1, 1, "Drone fingerprint", "DJI OcuSync (Air 2S, Mini 2, Mavic series): 15 kHz spacing."),
 ("fp_ocusync4", True, 0, 1, 1, "Drone fingerprint", "DJI OcuSync 4 (Mini 4 Pro): 30 kHz spacing."),
 ("fp_lightbridge", True, 0, 1, 1, "Drone fingerprint", "DJI Lightbridge (Inspire 2): 10.94 kHz spacing."),
 ("fp_narrow_wifi", True, 0, 1, 1, "Drone fingerprint", "Wi-Fi squeezed into 5 or 10 MHz (Mavic Mini). Ordinary routers don't do this."),
 ("custom_scs_khz", 0.0, 0, 400, 0.001, "Drone fingerprint", "Extra subcarrier spacing to look for, from find_fingerprint.py. 0 = off."),
 ("custom_cp_ratio", 0.125, 0.01, 0.3, 0.0001, "Drone fingerprint", "Prefix size for the extra pattern, from find_fingerprint.py."),
 ("cp_min_evidence", 5.0, 1, 30, 0.5, "Drone fingerprint", "Minimum significance per burst. 5 means odds of about 1 in 100,000 by chance."),
 ("evidence_cap", 12.0, 2, 50, 1, "Drone fingerprint", "Most evidence a single burst can add, so one odd burst cannot trigger alone."),
 ("min_symbols", 3, 2, 14, 1, "Drone fingerprint", "Shortest burst to test, in symbols."),
 ("wifi_reject", True, 0, 1, 1, "Drone fingerprint", "Throw out matches that are really Wi-Fi: Wi-Fi 6 shares its timing with DJI's narrow Wi-Fi. Turn off only for testing."),
 ("mast_reject", True, 0, 1, 1, "Drone fingerprint", "Throw out matches that are really a 5G phone mast (same timing as O4), by its own sync sequence. Turn off only for testing."),
 ("scan", True, 0, 1, 1, "Channel scan", "Search every channel for DJI's pattern even when no burst stands out. The best protection against misses. Needs the C++ core."),
 ("scan_min_evidence", 4.0, 1, 30, 0.5, "Channel scan", "Significance needed. 4 means about 1 chance hit in 10,000 channel blocks. Lower finds weaker drones."),
 ("scan_min_rho", 0.35, 0.05, 0.95, 0.01, "Channel scan", "Smallest pattern match accepted."),
 ("scan_margin", 0.12, 0, 0.8, 0.01, "Channel scan", "How far the match must beat wrong timings."),
 ("deep_scan", True, 0, 1, 1, "Weak-signal scan", "Search for wideband drone video below the noise floor. Slower."),
 ("deep_min_z", 6.5, 4, 15, 0.1, "Weak-signal scan", "Peak-to-background ratio needed. Raise for fewer false alarms."),
 ("deep_step_mhz", 5.0, 2, 10, 1, "Weak-signal scan", "Spacing of the channels searched."),
 ("snr_db", 6.0, 3, 25, 0.5, "Burst finder", "How far above the noise a burst must be."),
 ("dyn_range_db", 22.0, 6, 50, 1, "Burst finder", "Ignore energy this far below the strongest signal at the same instant (splatter)."),
 ("min_burst_us", 120, 30, 1000, 10, "Burst finder", "Ignore shorter bursts."),
 ("max_burst_us", 6000, 500, 50000, 500, "Burst finder", "Longer signals are analysed in pieces of this length."),
 ("min_bw_mhz", 0.5, 0.1, 5, 0.1, "Burst finder", "Ignore narrower signals."),
 ("noise_pct", 8, 1, 60, 1, "Burst finder", "Percentile used as the noise estimate for each frequency."),
 ("dc_notch_khz", 120, 0, 1000, 20, "Burst finder", "Ignore the receiver's own spike at the centre."),
 ("max_bursts", 1500, 50, 5000, 50, "Burst finder", "Most bursts analysed per 100 ms block (strongest first)."),
 ("hop_min_count", 4, 2, 50, 1, "Unknown hoppers", "Repeats needed to list an unknown hopper."),
 ("hop_min_snr", 15.0, 0, 50, 1, "Unknown hoppers", "Ignore weaker bursts here (noise fragments look like hoppers)."),
 ("hop_min_us", 300, 50, 3000, 10, "Unknown hoppers", "Ignore shorter bursts here."),
 ("hop_min_freqs", 3, 2, 40, 1, "Unknown hoppers", "Different frequencies needed."),
 ("bt_max_cv", 0.32, 0.05, 1, 0.01, "Unknown hoppers", "Envelope variation below this means constant-envelope (Bluetooth-like)."),
 ("bt_max_bw_mhz", 1.7, 0.5, 4, 0.1, "Unknown hoppers", "Widest signal still treated as Bluetooth."),
 ("dec_droneid", True, 0, 1, 1, "Decoders", "Decode DJI DroneID."),
 ("droneid_search", True, 0, 1, 1, "Decoders", "Also search DJI's known DroneID channels directly, so weak or overlapped broadcasts are found."),
 ("droneid_search_min", 0.2, 0.12, 0.9, 0.01, "Decoders", "Sync match needed in that search."),
 ("dec_wifi", True, 0, 1, 1, "Decoders", "Decode Wi-Fi MAC addresses and Wi-Fi Remote ID."),
 ("dec_ble", True, 0, 1, 1, "Decoders", "Decode Bluetooth LE adverts and Bluetooth Remote ID."),
 ("dec_rc", True, 0, 1, 1, "Decoders", "Read hobby remotes: FlySky, Spektrum, FrSky, Futaba, Graupner, ExpressLRS, Walkera, Hubsan and common toy drones."),
 ("lora_scan", True, 0, 1, 1, "Decoders", "Search every ExpressLRS channel for LoRa sweeps, even when no burst stands out. Finds this remote about 10 dB weaker. Slower."),
 ("analog_video", True, 0, 1, 1, "Decoders", "Look for analog FM video (PAL or NTSC) at 2.4 GHz. Wireless cameras send it too."),
 ("coded_per_block", 12, 0, 100, 1, "Decoders", "Most long narrow bursts per block tried as Bluetooth Long Range, which carries Remote ID on newer drones."),
 ("zigbee_per_block", 20, 0, 200, 5, "Decoders", "Most bursts per block tried as IEEE 802.15.4, which JR remotes use. Ordinary Zigbee is recognised and ignored."),
 ("flrc_per_block", 40, 0, 400, 5, "Decoders", "Most bursts per block tried as FLRC, the fast mode of the SX1280 radio (ExpressLRS F500/F1000, Skydroid, SIYI FT24)."),
 ("rc_max_per_block", 200, 0, 2000, 10, "Decoders", "Most narrow bursts per block checked for hobby remotes (strongest first). Lower is faster but can miss one."),
 ("dec_max_per_block", 25, 0, 500, 5, "Decoders", "Most Wi-Fi bursts decoded per 100 ms block. Fewer is faster."),
 ("turbo_iters", 6, 1, 12, 1, "Decoders", "DroneID error-correction effort."),
 ("zc_min", 0.25, 0.05, 0.95, 0.01, "Decoders", "Minimum DroneID sync match."),
]
DEFAULTS = {s[0]: s[1] for s in SPEC}

# Ready-made settings. "Never miss" is the default.
PRESETS = {
 "Never miss (DJI)": {},
 "Balanced": {"mac_min_frames": 3, "confirm_n": 3, "alarm_min_score": 15., "alarm_min_bursts": 3, "hold_n": 2, "cp_min_rho": 0.5, "cp_margin": 0.15, "snr_db": 8., "scan_min_evidence": 7.},
 "Few false alarms": {"mac_min_frames": 8, "alarm_min_score": 25., "alarm_min_bursts": 4, "confirm_m": 2, "confirm_n": 3, "hold_n": 0, "cp_min_rho": 0.55, "cp_margin": 0.15, "snr_db": 8., "scan_min_evidence": 9.},
}


class Params(dict):
    def __init__(self, over=None):
        super().__init__(DEFAULTS)
        for k, v in (over or {}).items():
            if k in DEFAULTS:
                lo, hi = next((s[2], s[3]) for s in SPEC if s[0] == k)
                d = DEFAULTS[k]
                if isinstance(d, bool):
                    self[k] = bool(v)
                else:
                    v = min(max(float(v), lo), hi)
                    self[k] = int(round(v)) if isinstance(d, int) else v
        self["confirm_m"] = min(self["confirm_m"], self["confirm_n"])

    __getattr__ = dict.__getitem__
