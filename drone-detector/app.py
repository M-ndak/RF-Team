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
import numpy as np
from dronedet import engine, evaluate, iqio
from dronedet.params import Params, SPEC

ROOT = os.path.dirname(os.path.abspath(__file__))
SETTINGS = os.path.join(ROOT, "settings.json")
ROWS = 160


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
        self.lock, self.gen, self.th = threading.Lock(), 0, None
        self.reset()

    def reset(self):
        self.st = {"state": "idle", "blocks": [], "windows": [], "candidates": [], "ids": {}, "info": {}, "speed": 0, "pos": 0}

    def stop(self):
        self.gen += 1
        if self.th and self.th.is_alive():
            self.th.join(20)

    def play(self, q):
        self.stop()
        g = self.gen
        p = Params(q.get("params"))
        src = iqio.Source(q["id"], q.get("fs"), q.get("fc"), q.get("half"), q.get("fmt"))
        self.reset()
        self.st.update(state="playing", info={"id": q["id"], "fs": src.fs, "fc": src.fc, "half": src.half, "duration": src.duration, "fmt": src.fmt,
                                              **iqio.label(q["id"])})
        pace, t0 = float(q.get("pace") or 0), time.time()

        def block(i):
            raw, f, dt, nt = i["image"] if i["image"] else (None, None, None, None)
            b = {"t0": i["t0"], "t1": i["t1"]}
            if raw is not None:
                k = int(i["offset"] / dt)
                r = raw[k:]
                cols = 50
                e = np.linspace(0, len(r), cols + 1).astype(int)
                m = np.stack([r[a:max(a + 1, z)].max(0) for a, z in zip(e[:-1], e[1:])])
                h = np.linspace(0, m.shape[1], ROWS + 1).astype(int)
                m = np.stack([m[:, a:max(a + 1, z)].max(1) for a, z in zip(h[:-1], h[1:])], 1)
                d = 10 * np.log10(m + 1e-12)
                if not hasattr(block, "lo"):
                    block.lo = float(np.percentile(d, 5))
                b["img"] = base64.b64encode(np.clip((d - block.lo + 2) * 4.6, 0, 255).astype(np.uint8).tobytes()).decode()
            b["marks"] = [[round(x["at"], 5), round(x["f"] / 1e6, 3), x["kind"], round(x["bw"] / 1e6, 2)] for x in i["bursts"]
                          if x["kind"] not in ("other",)][:400]
            with self.lock:
                self.st["blocks"].append(b)
                self.st["windows"] += i["windows"]
                self.st["candidates"] = i["tracker"].candidates()
                self.st["ids"] = dict(i["tracker"].ids)
                self.st["speed"], self.st["pos"] = i["speed"], i["t1"]
            if pace:
                time.sleep(max(0, (i["t1"] - float(q.get("start") or 0)) / pace - (time.time() - t0)))

        def work():
            try:
                stop = q.get("stop") or None
                r = engine.run(src, p, float(q.get("start") or 0), stop, block, True, lambda: self.gen != g)
                with self.lock:
                    self.st.update(state="done" if self.gen == g else "stopped", candidates=r["candidates"], ids=r["ids"], alarm=r["alarm"])
            except Exception as x:
                traceback.print_exc()
                self.st.update(state="error", error=f"{type(x).__name__}: {x}")
        self.th = threading.Thread(target=work, daemon=True)
        self.th.start()

    def view(self, since):
        with self.lock:
            s = self.st
            return {**{k: v for k, v in s.items() if k != "blocks"}, "blocks": s["blocks"][since:since + 12], "total": len(s["blocks"])}


class Evaluator:
    def __init__(self):
        self.res, self.state, self.n, self.halt, self.p, self.t0 = [], "idle", 0, False, Params(), 0
        self.err = ""

    def start(self, q):
        if self.state == "running":
            return
        self.res, self.state, self.n, self.halt, self.p, self.t0, self.err = [], "running", len(q["ids"]), False, Params(q.get("params")), time.time(), ""

        def work():
            try:
                evaluate.run_batch(q["ids"], q.get("params"), float(q.get("seconds") or 0), int(q.get("workers") or 2), self.res.append, lambda: self.halt,
                                   truth=q.get("truth"))
                os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
                base = os.path.join(ROOT, "results", time.strftime("%Y%m%d_%H%M%S"))
                evaluate.save_csv(self.res, base + ".csv")
                json.dump(clean({"params": dict(self.p), "metrics": evaluate.metrics(self.res, self.p)}), open(base + ".json", "w"), indent=1)
                self.state = "stopped" if self.halt else "done"
            except Exception as x:
                traceback.print_exc()
                self.state, self.err = "error", str(x)
        threading.Thread(target=work, daemon=True).start()

    def view(self):
        r = list(self.res)
        return {"state": self.state, "done": len(r), "n": self.n, "elapsed": time.time() - self.t0, "error": self.err, "metrics": evaluate.metrics(r, self.p) if r else None,
                "sweep": evaluate.sweep(r, self.p) if r else [],
                "files": [{k: x.get(k) for k in ("id", "name", "truth", "drone", "mode", "interference", "alarm", "peak", "error", "ids", "macs")} for x in r]}


PLAYER, EVAL = Player(), Evaluator()


def load_settings():
    try:
        return json.load(open(SETTINGS))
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
            return self.send({"spec": SPEC, "settings": load_settings(), "cpus": os.cpu_count(), "folder": ARGS.folder})
        if p == "/api/state":
            return self.send(PLAYER.view(int(q.split("=")[-1] or 0)))
        if p == "/api/eval":
            return self.send(EVAL.view())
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
                return self.send({"files": [{"id": i, "name": os.path.relpath(i, q["folder"]), "guess": iqio.guess(i), **iqio.label(i)} for i in f]})
            if self.path == "/api/play":
                PLAYER.play(q)
            elif self.path == "/api/stop":
                PLAYER.gen += 1
            elif self.path == "/api/eval":
                EVAL.start(q)
            elif self.path == "/api/evalstop":
                EVAL.halt = True
            elif self.path == "/api/settings":
                json.dump(q, open(SETTINGS, "w"), indent=1)
            else:
                return self.send({"error": "not found"}, 404)
            self.send({"ok": True})
        except Exception as x:
            traceback.print_exc()
            self.send({"error": f"{type(x).__name__}: {x}"}, 400)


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
