"""python tests/guitest.py [folder for screenshots]  - drives the real window without a screen: plays a generated recording,
runs a stand-in Pluto over the whole band, and checks every tab. A screen is not needed (Qt's offscreen mode)."""
import os
import sys
import tempfile
import time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(v, "1")
R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [R, os.path.join(R, "tests")]
import numpy as np
import synth as S

FS, FC = 20e6, 2437e6
bad = 0


def check(n, ok):
    global bad
    bad += not ok
    print(("PASS  " if ok else "FAIL  ") + n, flush=True)


def flight(k):
    """a drone flying a curve, 40 m up"""
    a = k * .35
    return dict(lat=18.5204 + 1e-3 * np.sin(a), lon=73.8567 + 1.4e-3 * (1 - np.cos(a)), alt=612., height=40. + k, heading=np.degrees(a) % 360, vn=9 * np.cos(a), ve=9 * np.sin(a), vu=.5)


def air(seconds, seed, fc, t0=0., drone=True):
    """what an antenna hears around fc: a DJI drone with DroneID, a Wi-Fi router, a phone on Bluetooth"""
    r = np.random.default_rng(seed)
    x = S.noise(int(seconds * FS), .1, seed)
    put = lambda s, rate, t, f, a: S.place(x, s, rate, FS, t, f, a) if abs(f) < 9.4e6 and t + len(s) / rate < seconds - 1e-4 else x
    for t in np.arange(.004, seconds, .02):
        if drone:
            put(S.lte_burst(72, 7, r), 15.36e6, t, r.uniform(2403e6, 2478e6) - fc if seconds < .1 else r.uniform(-8e6, 8e6), .5)
        put(S.bt_burst(625, r), 8e6, t + .008, (2402e6 + 1e6 * r.integers(0, 79)) - fc if seconds < .1 else r.integers(-8, 8) * 1e6, .6)
    for t in np.arange(.012, seconds, .1):
        put(S.ofdm6(S.beacon(b"HomeRouter", "001122334455", rid=False)), 20e6, t, 2437e6 - fc, .7)
    if drone:
        for k, t in enumerate(np.arange(.03, seconds, .3)):
            put(S.droneid_burst(S.droneid_payload(**flight(int((t0 + t) / .3)))), 15.36e6, t, (2429.5e6 if fc != 2437e6 else 2437e6) - fc, .8)
    return x.astype(np.complex64)


if __name__ == "__main__":
    from PySide6 import QtCore, QtWidgets as W
    from dronedet import gui, live, session
    shots = sys.argv[1] if len(sys.argv) > 1 else None
    tmp = tempfile.TemporaryDirectory()
    session.ROOT = tmp.name
    session.SETTINGS = os.path.join(tmp.name, "settings.json")
    air(3., 1, FC).tofile(os.path.join(tmp.name, "drone_20MSps_2437MHz.cf32"))
    air(1.5, 2, FC, drone=False).tofile(os.path.join(tmp.name, "nodrone_20MSps_2437MHz.cf32"))
    app = W.QApplication([])
    app.setStyle("Fusion")
    app.setStyleSheet(gui.CSS)
    gui.pg.setConfigOptions(imageAxisOrder="col-major")
    fails = []
    sys.excepthook = lambda *a: (fails.append(a[1]), sys.__excepthook__(*a))
    w = gui.Main(tmp.name)
    w.resize(1500, 920)
    w.show()

    def until(f, s=120):
        t = time.time()
        while time.time() - t < s:
            app.processEvents(QtCore.QEventLoop.AllEvents, 50)
            if f():
                return True
            time.sleep(.01)
        return False

    def snap(n):
        until(lambda: False, .6)
        if shots:
            w.grab().save(os.path.join(shots, n + ".png"))

    P = session.PLAYER
    names = lambda: [f["name"] for f in w.files]
    check("The folder is listed", until(lambda: len(w.files) == 2) and w.list.count() == 2)
    w.cores.setValue(2)
    w.list.setCurrentRow(names().index("drone_20MSps_2437MHz.cf32"))
    check("Rate and centre are read from the file name", (w.fs.value(), w.fc.value()) == (20, 2437))
    w.go.click()
    check("A recording plays to the end", until(lambda: P.st["state"] == "done" and w.seen >= P.base + len(P.st["blocks"])))
    until(lambda: False, .4)
    check("Monitor: alarm banner, picture, boxes and signal table", "DRONE" in w.bt.text() and w.mon.tl.d.max() > 100 and any(len(v) for v in w.mon.tl.pts.values()) and w.mon.cand.rowCount() > 1)
    check("Alarm log is filled for a recording too", w.mon.log.rowCount() >= 1 and w.mon.log.item(0, 1).text() == "drone_20MSps_2437MHz.cf32")
    snap("monitor")
    w.tabs.setCurrentWidget(w.spec)
    s = w.spec.store()
    check("Spectrum: waterfall, live trace, average and max hold are drawn", s is not None and s.n >= 299 and np.isfinite(s.d["peak"]).any() and len(w.spec.c_now.getData()[0]) > 900 and np.nanmax(s.hold) > np.nanmedian(s.d["avg"]) + 15)
    f = s.f[int(np.nanargmax(s.hold))] / 1e6
    check(f"Spectrum: strongest signal is where it was sent ({f:.1f} MHz)", 2427 < f < 2447)
    check("Spectrum: detections are marked on the waterfall", len(w.spec.dots.data) > 0)
    snap("spectrum")
    w.tabs.setCurrentWidget(w.ids)
    until(lambda: False, .3)
    e = next((e for e in w.ids.known.values() if e["class"] == "DroneID" and e.get("lat")), {})
    k = [flight(i) for i in range(12)]
    near = min(k, key=lambda q: abs(q["lat"] - e.get("lat", 0)) + abs(q["lon"] - e.get("lon", 0)))
    check("DroneID: position, altitude, height, heading, course and speed match what was sent", bool(e) and abs(e["lat"] - near["lat"]) < 6e-6 and abs(e["lon"] - near["lon"]) < 6e-6 and abs(e["altitude_m"] - 612) < .4
          and abs(e["height_m"] - near["height"]) < .4 and abs(e["heading"] - near["heading"]) < .1 and abs(e["course"] - near["heading"]) < 1 and abs(e["speed_ms"] - 9) < .1)
    v = {q: w.ids.v[q].text() for q in w.ids.v}
    check("Decoded IDs tab shows them: " + ", ".join(v[q] for q in ("@", "altitude_m", "heading", "speed_ms")), v["@"].startswith("18.52") and v["altitude_m"] == "612.0 m" and "m/s" in v["speed_ms"] and "\u00b0" in v["heading"])
    check("The flight path is drawn", len(w.ids.map.path.getData()[0]) >= 3)
    p = os.path.join(tmp.name, "pos.csv")
    w.ids.write_csv(p)
    check("Positions export as CSV", len(open(p).read().splitlines()) >= 4)
    snap("ids")
    w.tabs.setCurrentWidget(w.feat)
    until(lambda: False, .3)
    check("Features tab is filled", w.feat.t.rowCount() == len(gui.FEATURES) and w.feat.t.columnCount() > 3)
    session.save_features(P.tr.rows, os.path.join(tmp.name, "f.csv"))
    check("Every burst exports as CSV", len(open(os.path.join(tmp.name, "f.csv")).read().splitlines()) > 100)
    snap("features")
    w.tabs.setCurrentWidget(w.acc)
    w.acc.which.setCurrentIndex(2)
    w.acc.sec.setValue(1)
    w.acc.go.click()
    check("Accuracy test finishes and scores both files right", until(lambda: session.EVAL.state in ("done", "error")) and session.EVAL.state == "done")
    w.acc.poll()
    check("Accuracy: " + ", ".join(c.n.text() for c in w.acc.k), w.acc.k[0].n.text() == "100.0%" and w.acc.k[1].n.text() == "0.0%")
    w.par.w["alarm_min_score"][0].setValue(200)
    check("A changed alarm level re-scores without running again", w.acc.k[0].n.text() != "" and session.EVAL.view(w.P)["rescored"])
    w.par.rst.click()
    snap("accuracy")

    # ---- live, with a stand-in for the Pluto that hears a different part of the band on every channel
    class Fake(live.PlutoSource):
        def open(s):
            s.k = 0

        def grab(s, fc, n):
            s.k += 1
            s.gain = 40
            time.sleep(.02)
            return air(s.dwell, 100 + s.k, fc, s.k * s.dwell)

        def close(s):
            pass
    real, live.PlutoSource = live.PlutoSource, Fake
    w.tabs.setCurrentWidget(w.mon)
    w.r_live.setChecked(True)
    w.go.click()
    check("Live: the alarm comes on", until(lambda: w.ban.property("s") == "al", 90))
    check("Live: it stays on suspicious channels", until(lambda: bool((P.st.get("rx") or {}).get("focus")), 60) and until(lambda: "every second snapshot" in w.bs.text(), 10))
    until(lambda: w.seen > 90, 150)
    check("Live: alarm log is kept", bool(P.events) and P.events[0]["source"] == "Live" and os.path.exists(os.path.join(tmp.name, "results", "live_log.csv")))
    snap("live_monitor")
    w.tabs.setCurrentWidget(w.spec)
    b = w.spec.stores["band"]
    check("Live spectrum: the whole band is put together from the channels", w.spec.view.currentData() == "band" and b.f[0] < 2402e6 and b.f[-1] > 2483e6 and np.isfinite(b.d["peak"][0]).mean() > .98)
    snap("live_spectrum")
    w.spec.view.setCurrentIndex(3)
    check("Live spectrum: a single channel can be picked", w.spec.store() is not b and w.spec.store().n > 0)
    w.spec.freeze.setChecked(True)
    n = w.spec.store().n
    until(lambda: False, 1)
    check("Freeze holds the picture", w.spec.store().n == n)
    w.spec.freeze.setChecked(False)
    w.halt.click()
    check("Stop works", until(lambda: P.st["state"] in ("stopped", "done"), 30))
    live.PlutoSource = real
    w.go.click()
    check("Without a Pluto the app says what is wrong", until(lambda: P.st["state"] == "error", 30) and until(lambda: "Pluto" in w.bs.text(), 5))
    w.par.w["hold_n"][0].setValue(9)
    w.save()
    check("Settings are kept", session.load_settings()["params"]["hold_n"] == 9 and session.load_settings()["ui"]["live"])
    pool = P.pool
    w.close()
    if pool:
        pool[0].shutdown(wait=True)
    check("No errors in the window code", not fails)
    print("\nAll good" if not bad else f"\n{bad} problem(s)", flush=True)
    os._exit(bool(bad))
