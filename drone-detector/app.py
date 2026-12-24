"""Drone detector test bench. Run:  python app.py   then use the page that opens.
Everything stays on this computer: the server only listens on 127.0.0.1."""
import argparse
import base64
import json
import os
import sys
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from concurrent.futures import ProcessPoolExecutor
# every worker process would otherwise reserve memory for one maths thread per CPU core, which can fill the Windows paging file
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import numpy as np
from dronedet import __version__, engine, evaluate, iqio, live, native
from dronedet.params import Params, SPEC, PRESETS

ROOT = os.path.dirname(os.path.abspath(__file__))
SETTINGS = os.path.join(ROOT, "settings.json")
CORES = max(1, min(4, (os.cpu_count() or 2) - 1))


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
        self.lock, self.gen, self.th, self.pool = threading.Lock(), 0, None, None
        self.tr = None
        self.reset()

    def drop_pool(self):
        if self.pool:
            self.pool[0].shutdown(wait=False, cancel_futures=True)
            self.pool = None

    def reset(self):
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
        s = live.PlutoSource(L.get("uri") or "ip:192.168.2.1", plan, fs, dwell, float(L.get("gain") if L.get("gain") is not None else 50), bool(L.get("auto")))
        return s, {"truth": t, "drone": "a drone is flying" if t else "", "set": "live"}

    def log(self, i):
        """alarm start and end times, kept in results/live_log.csv"""
        for w in i["windows"]:
            if w["alarm"] != self.on:
                self.on = w["alarm"]
                c = [x["label"] for x in i["tracker"].candidates() if x["verdict"] == "DRONE"]
                e = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "event": "alarm" if self.on else "clear", "score": w["score"], "what": "; ".join(dict.fromkeys(c)) if self.on else ""}
                self.st["events"] = ([e] + self.st.get("events", []))[:50]
                if not self.st["info"].get("sim"):
                    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
                    f = os.path.join(ROOT, "results", "live_log.csv")
                    new = not os.path.exists(f)
                    with open(f, "a", encoding="utf8") as h:
                        h.write(("time,event,evidence,what\n" if new else "") + f"{e['time']},{e['event']},{e['score']},\"{e['what']}\"\n")

    def capture(self, i, src, truth):
        """save the snapshot behind an alarm, so a false one can be replayed and studied. 16-bit IQ, about 4 MB each"""
        if self.caps >= 100 or i["iq"] is None or not any(w["hit"] for w in i["windows"]):
            return
        d = os.path.join(ARGS.folder if os.path.isdir(ARGS.folder) else os.path.join(ROOT, "results"), "Captures")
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
        src, lab = self.source(q)
        lv = bool(q.get("live"))
        self.reset()
        self.on, self.caps = False, 0
        self.st.update(state="playing", info={"id": q.get("id"), "live": lv, "sim": lv and bool(q["live"].get("sim")), "auto": lv and bool(q["live"].get("auto")), "lo": getattr(src, "lo", src.fc - src.half), "hi": getattr(src, "hi", src.fc + src.half),
                                              "plan": getattr(src, "plan", [src.fc]), "sweep": getattr(src, "dwell", 0) * len(getattr(src, "plan", [])), "fs": src.fs, "fc": src.fc, "half": src.half, "duration": src.duration, "fmt": src.fmt,
                                              **lab, "expect": iqio.expect(lab.get("drone"), lab.get("set"))})
        pace, t0 = float(q.get("pace") or 0), time.time()

        def block(i):
            b, d = {"t0": i["t0"], "t1": i["t1"], "fc": i["fc"]}, i["image"]
            if d is not None:
                if not hasattr(block, "lo"):
                    block.lo = float(np.percentile(d, 5))
                b["img"] = base64.b64encode(np.clip((d - block.lo + 2) * 4.6, 0, 255).astype(np.uint8).tobytes()).decode()
            b["marks"] = [[round(x["at"], 5), round(x["f"] / 1e6, 3), x["kind"], round(x["bw"] / 1e6, 2)] for x in i["bursts"]
                          if x["kind"] not in ("other",)][:400]
            with self.lock:
                self.st["blocks"].append(b)
                self.st["windows"] += i["windows"]
                if lv:                                  # keep a long live session small
                    self.st["windows"] = self.st["windows"][-200:]
                    if len(self.st["blocks"]) > 400:
                        self.base += 200
                        del self.st["blocks"][:200]
                    self.st["rx"] = {"coverage": src.coverage, "clip": src.clip, "gain": src.gain, "fc": i["fc"]}
                    self.log(i)
                    if q["live"].get("save"):
                        self.capture(i, src, lab.get("truth"))
                self.st["candidates"] = i["tracker"].candidates()
                self.st["ids"], self.tr = dict(i["tracker"].ids), i["tracker"]
                self.st["dec"] = i["tracker"].decoded()
                self.st["features"] = i["tracker"].features()
                self.st["speed"], self.st["pos"] = i["speed"], i["t1"]
            if pace and not lv:
                time.sleep(max(0, (i["t1"] - float(q.get("start") or 0)) / pace - (time.time() - t0)))

        def work():
            try:
                stop = q.get("stop") or None
                r = engine.run(src, p, 0. if lv else float(q.get("start") or 0), None if lv else stop, block, True, lambda: self.gen != g, *self.cores(q.get("cores")))
                with self.lock:
                    self.st.update(state="done" if self.gen == g else "stopped", candidates=r["candidates"], ids=r["ids"], alarm=r["alarm"])
            except Exception as x:
                traceback.print_exc()
                self.st.update(state="error", error=str(x) if isinstance(x, live.LiveError) else f"{type(x).__name__}: {x}")
        self.th = threading.Thread(target=work, daemon=True)
        self.th.start()

    def view(self, since):
        with self.lock:
            s = self.st
            return {**{k: v for k, v in s.items() if k != "blocks"}, "blocks": s["blocks"][max(0, since - self.base):max(0, since - self.base) + 12], "first": max(since, self.base),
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


RULES = 7
PLAYER, EVAL = Player(), Evaluator()


def load_settings():
    try:
        s = json.load(open(SETTINGS))
        if s.get("rules") != RULES:                      # saved under older alarm rules: keep the folder, drop the values
            s.pop("params", None)
        return s
    except Exception:
        return {}


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, o, code=200, ct="application/json"):
        b = o if isinstance(o, bytes) else json.dumps(clean(o)).encode()
        self.send_response(code)
        self.send_header("Content-Type", ct)
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(b)

    def ok_host(self):
        return (self.headers.get("Host") or "").split(":")[0] in ("127.0.0.1", "localhost")

    def do_GET(self):
        if not self.ok_host():
            return self.send({"error": "local only"}, 403)
        p, _, q = self.path.partition("?")
        if p == "/":
            return self.send(open(os.path.join(ROOT, "web", "index.html"), "rb").read(), ct="text/html; charset=utf-8")
        if p == "/api/spec":
            return self.send({"spec": SPEC, "presets": PRESETS, "core": bool(native.lib), "settings": load_settings(), "cpus": os.cpu_count(), "cores": CORES, "version": __version__, "folder": ARGS.folder})
        if p == "/api/state":
            return self.send(PLAYER.view(int(q.split("=")[-1] or 0)))
        if p == "/api/features.csv":
            head = "time_s,signal,freq_mhz,bandwidth_mhz,length_us,snr_db,envelope_cv,papr_db,kurtosis,spectral_flatness,freq_deviation_khz,pattern_match,wrong_timing_match,evidence,pattern"
            rows = PLAYER.tr.rows if PLAYER.tr else []
            return self.send("\n".join([head] + [",".join(f"{v:.6g}" if isinstance(v, float) else str(v) for v in r) for r in list(rows)]).encode(), ct="text/csv")
        self.send({"error": "not found"}, 404)

    def do_POST(self):
        if not self.ok_host() or "application/json" not in (self.headers.get("Content-Type") or ""):
            return self.send({"error": "local only"}, 403)
        try:
            q = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
            if self.path == "/api/scan":
                if not os.path.isdir(q["folder"]):
                    return self.send({"error": "That folder doesn't exist."}, 400)
                f = iqio.scan(q["folder"])
                sp = iqio.splits(f)
                return self.send({"files": [{"id": i, "name": os.path.relpath(i, q["folder"]), "split": sp[i], "guess": iqio.guess(i), **iqio.label(i)} for i in f]})
            if self.path == "/api/play":
                if EVAL.state == "running":
                    return self.send({"error": "The accuracy test is running. Stop it first."}, 400)
                PLAYER.play(q)
            elif self.path == "/api/pluto":
                PLAYER.stop()
                return self.send(live.check(q.get("uri") or "ip:192.168.2.1"))
            elif self.path == "/api/stop":
                PLAYER.gen += 1
            elif self.path == "/api/eval":
                EVAL.start(q)
            elif self.path == "/api/evalview":
                return self.send(EVAL.view(q.get("params")))
            elif self.path == "/api/evalstop":
                EVAL.halt = True
            elif self.path == "/api/settings":
                json.dump({**q, "rules": RULES}, open(SETTINGS, "w"), indent=1)
            else:
                return self.send({"error": "not found"}, 404)
            self.send({"ok": True})
        except Exception as x:
            traceback.print_exc()
            self.send({"error": str(x) if isinstance(x, (live.LiveError, ValueError)) else f"{type(x).__name__}: {x}"}, 400)


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--folder", default=r"D:\Drone Datasets" if os.name == "nt" else os.path.expanduser("~"))
    a.add_argument("--port", type=int, default=8737)
    a.add_argument("--no-browser", action="store_true")
    ARGS = a.parse_args()
    srv = ThreadingHTTPServer(("127.0.0.1", ARGS.port), H)
    u = f"http://127.0.0.1:{ARGS.port}/"
    print("Drone detector running at", u, "- press Ctrl+C to quit")
    if not ARGS.no_browser:
        threading.Timer(0.8, webbrowser.open, [u]).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        sys.exit(0)
