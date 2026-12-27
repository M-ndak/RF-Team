"""What the app does, without the window: plays recordings, runs the live receiver, keeps the logs and scores recordings.
The window (gui.py) only reads from here, so all of this can be tested without a screen."""
import csv
import json
import os
import threading
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from . import __version__, engine, evaluate, iqio, live, pcradio
from .params import Params

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SETTINGS = os.path.join(ROOT, "settings.json")
CORES = max(1, min(4, (os.cpu_count() or 2) - 1))
RULES = 7                                            # raise when the alarm rules or their defaults change
FOLDER = r"D:\Drone Datasets" if os.name == "nt" else os.path.expanduser("~")
KEEP_BLOCKS = 600                                    # blocks kept for the display


def clean(o):
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, np.generic):
        o = o.item()
    if isinstance(o, float) and (o != o or o in (float("inf"), float("-inf"))):
        return None
    return o


class Player:
    def __init__(self):
        self.lock, self.gen, self.th, self.pool, self.radios, self.folder, self.events = threading.Lock(), 0, None, None, None, FOLDER, []
        self.tr = None
        self.reset()

    def drop_pool(self):
        if self.pool:
            self.pool[0].shutdown(wait=False, cancel_futures=True)
            self.pool = None

    def reset(self):
        self.known, self.logged = {}, {}             # identities of this run, and when each was last written to the log
        self.st = {"state": "idle", "blocks": [], "windows": [], "candidates": [], "ids": {}, "features": [], "info": {}, "speed": 0, "pos": 0}
        self.base = 0

    def cores(self, n):
        """start the worker processes once and keep them, because starting them is slow"""
        n = max(1, min(int(n or CORES), 16))
        if n == 1:
            return None, 1
        if self.pool is None or self.pool[1] != n or getattr(self.pool[0], "_broken", False):
            if self.pool:
                self.pool[0].shutdown(wait=False)
            if os.name == "posix":                      # one shared memory tracker for parent and workers
                from multiprocessing import resource_tracker
                resource_tracker.ensure_running()
            self.pool = (ProcessPoolExecutor(n), n)
        return self.pool

    def stop(self):
        self.gen += 1
        if self.th and self.th.is_alive():
            self.th.join(20)

    def source(self, q):
        """a recording, a Pluto, or a recording pretending to be a Pluto"""
        if not q.get("live"):
            s = iqio.Source(q["id"], q.get("fs"), q.get("fc"), q.get("half"), q.get("fmt"))
            return s, iqio.label(q["id"])
        L = q["live"]
        fs, dwell = float(L.get("fs") or 20e6), min(max(float(L.get("dwell") or .05), .02), .2)
        if not 3e6 <= fs <= 61.44e6:
            raise ValueError("The sample rate must be 3 to 61.44 MS/s.")
        plan = live.SCAN if L.get("scan") else [float(L.get("fc") or 2437e6)]
        if not all(325e6 <= f <= 3.8e9 for f in plan):
            raise ValueError("A Pluto tunes from 325 to 3800 MHz.")
        t = {"drone": 1, "clean": 0}.get(L.get("truth"))
        if L.get("sim"):
            if not q.get("id"):
                raise ValueError("Pick a recording to replay first.")
            r = iqio.Source(q["id"])
            return live.SimSource(r, plan, fs, dwell), iqio.label(q["id"])
        if L.get("nopluto"):
            return pcradio.NoPluto(), {"truth": t, "drone": "a drone is flying" if t else "", "set": "live"}
        s = live.PlutoSource(L.get("uri") or "ip:192.168.2.1", plan, fs, dwell, float(L.get("gain") if L.get("gain") is not None else 50), bool(L.get("auto")))
        return s, {"truth": t, "drone": "a drone is flying" if t else "", "set": "live"}

    def log(self, i, live):
        """alarms, for the Alarm log tab. The list stays when the next recording starts. Live ones also go to results/live_log.csv"""
        new = []
        for w in i["windows"]:
            c = list(dict.fromkeys(x["label"] for x in i["tracker"].candidates() if x["verdict"] == "DRONE")) if w["alarm"] else []
            if w["alarm"] != self.on:
                self.on, self.heard = w["alarm"], set(c)
                new.append((w, "alarm" if self.on else "clear", c))
            elif set(c) - self.heard:                    # another drone or link joins while the alarm is already on
                new.append((w, "also heard", [x for x in c if x not in self.heard]))
                self.heard |= set(c)
        info = self.st["info"]
        for w, event, c in new:
            e = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "source": "Live" if live and not info.get("sim") else os.path.basename(str(info.get("id") or "").replace("\\", "/")), "at": None if live else w["t0"],
                 "event": event, "score": w["score"], "what": "; ".join(c)}
            self.events = ([e] + self.events)[:500]
            if live and not info.get("sim"):
                os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
                f = os.path.join(ROOT, "results", "live_log.csv")
                fresh = not os.path.exists(f)
                with open(f, "a", encoding="utf8", newline="") as h:
                    k = csv.writer(h)
                    if fresh:
                        k.writerow(["time", "event", "evidence", "what"])
                    k.writerow([e["time"], e["event"], e["score"], e["what"]])

    def remember(self, ids, log):
        """identities stay on the screen after the detector has forgotten them. Positions also go to results/drone_positions.csv"""
        for k, e in list(ids.items()):
            old = self.known.get(k)
            e = dict(e)
            if old and e["first"] > old["first"]:    # forgotten and heard again: carry on counting
                carry = old.get("carry", 0) if e["first"] == old.get("from") else old["n"]
                tr = [q for q in old.get("track", []) if not e.get("track") or q[0] < e["track"][0][0]]
                e.update(carry=carry, n=e["n"] + carry, **{"from": e["first"], "first": old["first"]}, track=tr + e.get("track", []))
            self.known[k] = e
            if log and e["class"] not in ("Wi-Fi", "BLE", "Remote control") and time.time() - self.logged.get(k, 0) >= 1 and e.get("wall") != self.logged.get(k + "#"):
                self.logged[k], self.logged[k + "#"] = time.time(), e.get("wall")
                os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
                f = os.path.join(ROOT, "results", "drone_positions.csv")
                new = not os.path.exists(f)
                with open(f, "a", encoding="utf8", newline="") as h:
                    w = csv.writer(h)
                    if new:
                        w.writerow(FIELDS)
                    w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), e["class"], e.get("serial") or k, e.get("model", ""), e["n"], *[e.get(q, "") for q in FIELDS[5:]]])
        if len(self.known) > 2000:
            for k in sorted((k for k, e in self.known.items() if e["class"] in ("Wi-Fi", "BLE") and not e.get("vendor")), key=lambda k: self.known[k]["wall"])[:500]:
                del self.known[k]

    def capture(self, i, src, truth):
        """save the snapshot behind an alarm, so a false one can be replayed and studied. 16-bit IQ, about 4 MB each"""
        if self.caps >= 100 or i["iq"] is None or not any(w["hit"] for w in i["windows"]):
            return
        d = os.path.join(self.folder if os.path.isdir(self.folder) else os.path.join(ROOT, "results"), "Captures")
        os.makedirs(d, exist_ok=True)
        x = i["iq"]
        a = max(float(np.abs(x.view(np.float32)).max()), 1e-9)
        n = f"alarm_{ {1: 'drone', 0: 'nodrone'}.get(truth, 'unknown') }_{time.strftime('%Y%m%d_%H%M%S')}_{self.caps:03d}_{src.fs / 1e6:g}MSps_{i['fc'] / 1e6:g}MHz.cs16"
        (x.view(np.float32) / a * 32000).astype("<i2").tofile(os.path.join(d, n))
        self.caps += 1
        self.st["caps"] = {"n": self.caps, "dir": d}

    def play(self, q):
        self.stop()
        g = self.gen
        p = Params(q.get("params"))
        self.folder = q.get("folder") or self.folder
        src, lab = self.source(q)
        lv = bool(q.get("live"))
        L = q.get("live") or {}
        if lv and not L.get("sim"):
            src.side = pcradio.Radios(L.get("pcwifi"), L.get("pcbt"), L.get("esp32") or "")
            if L.get("nopluto") and not src.side:
                raise ValueError("Without a Pluto, tick at least one of the other radios.")
        self.reset()
        self.on, self.caps, self.heard = False, 0, set()
        self.st.update(state="playing", info={"id": q.get("id"), "live": lv, "sim": lv and bool(q["live"].get("sim")), "auto": lv and bool(q["live"].get("auto")), "nopluto": bool(L.get("nopluto")), "scan": len(getattr(src, "plan", [])) > 1, "dwell": getattr(src, "dwell", 0), "lo": getattr(src, "lo", src.fc - src.half), "hi": getattr(src, "hi", src.fc + src.half),
                                              "plan": getattr(src, "plan", [src.fc]), "sweep": getattr(src, "dwell", 0) * len(getattr(src, "plan", [])), "fs": src.fs, "fc": src.fc, "half": src.half, "duration": src.duration, "fmt": src.fmt,
                                              **lab, "expect": iqio.expect(lab.get("drone"), lab.get("set"))})
        pace, t0 = float(q.get("pace") or 0), time.time()

        def block(i):
            b = {"t0": i["t0"], "t1": i["t1"], "fc": i["fc"], "img": i["image"], "spec": i["spectrum"], "gain": i["rx"]["gain"], "clip": i["rx"]["clip"], "extra": i["rx"]["extra"]}
            b["marks"] = [[round(x["at"], 5), round(x["f"] / 1e6, 3), x["kind"], round(x["bw"] / 1e6, 2)] for x in i["bursts"] + i["weak"]
                          if x["kind"] != "other" and not x.get("side")][:400]
            with self.lock:
                self.st["blocks"].append(b)
                self.st["windows"] += i["windows"]
                if len(self.st["blocks"]) > KEEP_BLOCKS:
                    self.base += KEEP_BLOCKS // 2
                    del self.st["blocks"][:KEEP_BLOCKS // 2]
                if lv:                                  # keep a long live session small
                    self.st["windows"] = self.st["windows"][-200:]
                    self.st["rx"] = {"coverage": src.coverage, **i["rx"], "fc": i["fc"], "focus": sorted(src.focus), "radios": src.side.status if src.side else []}
                    if q["live"].get("save"):
                        self.capture(i, src, lab.get("truth"))
                self.log(i, lv)
                self.st["candidates"] = i["tracker"].candidates()
                self.remember(i["tracker"].ids, lv and not L.get("sim"))
                self.st["ids"], self.tr = dict(i["tracker"].ids), i["tracker"]
                self.st["dec"] = i["tracker"].decoded()
                self.st["features"] = i["tracker"].features()
                self.st["speed"], self.st["pos"] = i["speed"], i["t1"]
            if pace and not lv:
                time.sleep(max(0, (i["t1"] - float(q.get("start") or 0)) / pace - (time.time() - t0)))

        def work():
            try:
                stop = q.get("stop") or None
                if getattr(src, "side", None):
                    src.side.start()
                r = engine.run(src, p, 0. if lv else float(q.get("start") or 0), None if lv else stop, block, True, lambda: self.gen != g, *self.cores(q.get("cores")))
                with self.lock:
                    self.st.update(state="done" if self.gen == g else "stopped", candidates=r["candidates"], ids=r["ids"], alarm=r["alarm"])
            except Exception as x:
                traceback.print_exc()
                self.st.update(state="error", error=str(x) if isinstance(x, live.LiveError) else f"{type(x).__name__}: {x}")
            finally:
                if getattr(src, "side", None):
                    src.side.stop()
        self.th = threading.Thread(target=work, daemon=True)
        self.th.start()

    def view(self, since):
        with self.lock:
            s = self.st
            return {**{k: v for k, v in s.items() if k != "blocks"}, "windows": list(s["windows"]), "known": dict(self.known), "events": list(self.events), "blocks": s["blocks"][max(0, since - self.base):max(0, since - self.base) + 40], "first": max(since, self.base),
                    "total": self.base + len(s["blocks"])}


class Evaluator:
    """scores many recordings, one after the other on all cores, so the numbers move with every decision window"""

    def __init__(self):
        self.res, self.state, self.n, self.halt, self.p, self.t0, self.err, self.now, self.sec, self.total = [], "idle", 0, False, Params(), 0, "", "", 0., 1.

    def start(self, q):
        if self.state == "running":
            return
        PLAYER.stop()
        ids, secs = q["ids"], float(q.get("seconds") or 0)
        self.res, self.state, self.n, self.halt, self.p, self.t0, self.err, self.sec = [], "running", len(ids), False, Params(q.get("params")), time.time(), "", 0.
        self.total = len(ids) * (secs or 2.)
        pool, n = PLAYER.cores(q.get("cores"))

        def one(sid):
            nonlocal pool, n
            r = {"id": sid, "name": os.path.basename(sid.replace("\\", "/")), **iqio.label(sid), "windows": [], "alarm": False, "seconds": 0., "peak": 0, "dec": None}
            self.now = r["name"]
            self.res.append(r)
            base = self.sec
            try:
                s = iqio.Source(sid)
                stop = min(secs or s.duration, s.duration)

                def block(i):
                    r["windows"] = r["windows"] + [evaluate.pack(w) for w in i["windows"]]
                    r["seconds"], self.sec = i["t1"], base + i["t1"]
                    r["dec"] = i["tracker"].decoded()
                    r["alarm"], r["peak"] = any(w[5] for w in r["windows"]), max([w[0] for w in r["windows"]] + [0])
                try:
                    engine.run(s, self.p, 0, stop, block, False, lambda: self.halt, pool, n)
                except Exception:
                    if pool is None or self.halt:
                        raise
                    traceback.print_exc()                  # usually out of memory: finish this and the rest in one process
                    PLAYER.drop_pool()
                    pool, n, self.sec = None, 1, base
                    r.update(windows=[], alarm=False, seconds=0., peak=0, dec=None)
                    engine.run(s, self.p, 0, stop, block, False, lambda: self.halt, pool, n)
            except Exception as x:
                traceback.print_exc()
                r["error"] = f"{type(x).__name__}: {x}"

        def work():
            try:
                for sid in ids:
                    if self.halt:
                        break
                    one(sid)
                if any(r["windows"] for r in self.res):
                    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
                    base = os.path.join(ROOT, "results", time.strftime("%Y%m%d_%H%M%S"))
                    evaluate.save_csv(self.res, base + ".csv")
                    with open(base + ".json", "w") as f:
                        json.dump(clean({"version": __version__, "params": dict(self.p), "metrics": evaluate.metrics(self.res, self.p), "identities": evaluate.identities(self.res)}), f, indent=1)
                self.state = "stopped" if self.halt else "done"
            except Exception as x:
                traceback.print_exc()
                self.state, self.err = "error", str(x)
        threading.Thread(target=work, daemon=True).start()

    def view(self, params=None):
        """with params, the alarm rule is re-applied to what was already measured, so sliders act at once"""
        r = [x for x in list(self.res) if x["windows"] or x.get("error")]
        p = Params({**self.p, **{k: params[k] for k in ("alarm_min_score", "alarm_min_bursts", "confirm_m", "confirm_n", "hold_n", "id_alarms", "mac_alarms") if k in params}}) if params else self.p
        m = evaluate.metrics(r, p, None if p == self.p else p.alarm_min_score) if r else None
        el = time.time() - self.t0
        return {"state": self.state, "done": len(self.res) - (self.state == "running"), "n": self.n, "now": self.now, "elapsed": el, "sec": self.sec, "total": self.total,
                "error": self.err, "metrics": m, "sweep": evaluate.sweep(r, p) if r else [], "rescored": p != self.p,
                "identities": evaluate.identities(r), "files": [{**{k: x.get(k) for k in ("id", "name", "truth", "drone", "mode", "interference", "peak", "error", "dec")},
                           "alarm": x["alarm"] if p == self.p else any(evaluate.rule(x["windows"], p, p.alarm_min_score)[0]), "windows": len(x["windows"])} for x in r]}


FIELDS = ["time", "kind", "id", "model", "frames", "lat", "lon", "altitude_m", "height_m", "heading", "course", "speed_ms", "v_up", "pilot_lat", "pilot_lon", "home_lat", "home_lon", "gps_time", "state", "note"]


def save_features(rows, path):
    head = "time_s,signal,freq_mhz,bandwidth_mhz,length_us,snr_db,envelope_cv,papr_db,kurtosis,spectral_flatness,freq_deviation_khz,pattern_match,wrong_timing_match,evidence,pattern"
    with open(path, "w", encoding="utf8", newline="\n") as f:
        f.write("\n".join([head] + [",".join(f"{v:.6g}" if isinstance(v, float) else str(v) for v in r) for r in list(rows)]) + "\n")


def load_settings():
    try:
        s = json.load(open(SETTINGS, encoding="utf8"))
        if s.get("rules") != RULES:                  # saved under older alarm rules: keep the rest, drop the values
            s.pop("params", None)
        return s
    except Exception:
        return {}


def save_settings(s):
    with open(SETTINGS, "w", encoding="utf8") as f:
        json.dump({**clean(s), "rules": RULES}, f, indent=1)


def recordings(folder):
    """every recording in a folder, with what its name says it holds"""
    if not os.path.isdir(folder):
        raise ValueError("That folder doesn't exist.")
    f = iqio.scan(folder)
    sp = iqio.splits(f)
    return [{"id": i, "name": os.path.relpath(i, folder), "split": sp[i], "guess": iqio.guess(i), **iqio.label(i)} for i in f]


PLAYER, EVAL = Player(), Evaluator()
