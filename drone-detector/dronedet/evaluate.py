"""Batch scoring: runs many recordings and works out detection rate, false alarms and accuracy."""
import csv
import math
import os
from concurrent.futures import ProcessPoolExecutor, as_completed
from .params import Params


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def job(a):
    sid, params, seconds, over, truth = a
    os.environ["OMP_NUM_THREADS"] = "1"
    from . import iqio, engine
    lab = iqio.label(sid)
    if truth is not None:
        lab["truth"] = truth
    r = {"id": sid, "name": os.path.basename(sid.replace("\\", "/")), **lab}
    try:
        s = iqio.Source(sid, **over)
        o = engine.run(s, Params(params), 0, min(seconds or s.duration, s.duration))
        r.update(windows=[(w["score"], w["n"], bool(w["hit"]), w["id"], w["mac"], w["alarm"]) for w in o["windows"]], alarm=o["alarm"], seconds=o["seconds"], took=o["took"],
                 peak=max([w["score"] for w in o["windows"]] + [0]),
                 ids=[{"key": k, **{q: e.get(q) for q in ("class", "n", "model", "vendor", "ssid", "serial")}} for k, e in o["ids"].items()
                      if e.get("vendor") or e["class"] not in ("Wi-Fi", "BLE")],
                 macs=sum(e["class"] in ("Wi-Fi", "BLE") for e in o["ids"].values()))
    except Exception as x:
        r["error"] = f"{type(x).__name__}: {x}"
    return r


def rule(wins, p, min_score):
    """re-apply the alarm rule at another evidence threshold without re-running the detector"""
    m = 1 if len(wins) < 1.5 * p.confirm_m else p.confirm_m
    h, out = [], []
    for s, n, hit, i, mc, al in wins:
        rule_hit = s >= min_score and n >= p.alarm_min_bursts
        h.append(rule_hit)
        out.append(bool((i and p.id_alarms) or (mc and p.mac_alarms) or sum(h[-p.confirm_n:]) >= m))
    return out, m


def metrics(res, p, min_score=None):
    tp = fn = fp = tn = 0
    ftp = ffn = ffp = ftn = 0
    neg_s, events = 0.0, 0
    grp = {}
    for r in res:
        if r.get("error") or r["truth"] is None or not r["windows"]:
            continue
        if min_score is None:
            al = [w[5] for w in r["windows"]]
            m = 1 if len(al) < 1.5 * p.confirm_m else p.confirm_m
        else:
            al, m = rule(r["windows"], p, min_score)
        a = al[m - 1:]                       # the first M-1 windows can't alarm by design
        k, any_ = sum(a), any(a)
        if r["truth"]:
            tp, fn = tp + k, fn + len(a) - k
            ftp, ffn = ftp + any_, ffn + (not any_)
        else:
            fp, tn = fp + k, tn + len(a) - k
            ffp, ftn = ffp + any_, ftn + (not any_)
            neg_s += r["seconds"]
            events += sum(1 for i, v in enumerate(al) if v and (i == 0 or not al[i - 1]))
        for g in (("drone", r["drone"] if r["truth"] else f"No drone ({r['interference']})"), ("mode", r["mode"]), ("interference", r["interference"])):
            if g[0] != "drone" and not r["truth"]:
                continue
            q = grp.setdefault(g, {"files": 0, "file_alarms": 0, "win": 0, "win_alarms": 0, "peak": [], "truth": r["truth"]})
            q["files"] += 1
            q["file_alarms"] += any_
            q["win"] += len(a)
            q["win_alarms"] += k
            q["peak"].append(r["peak"])
    P, N = tp + fn, fp + tn
    d = lambda a, b: a / b if b else None
    tpr, fpr = d(tp, P), d(fp, N)
    # exact-ish Poisson 95 % upper bound on false-alarm events per hour (3.0 when none were seen)
    ub = (events + 1.92 + 1.96 * math.sqrt(events + 0.96)) if events else 3.0
    prec = d(tp, tp + fp)
    return {"tp": tp, "fn": fn, "fp": fp, "tn": tn, "detection": tpr, "detection_ci": wilson(tp, P), "false_alarm": fpr, "false_alarm_ci": wilson(fp, N),
            "accuracy": d(tp + tn, P + N), "balanced": (tpr + 1 - fpr) / 2 if P and N else None, "precision": prec,
            "f1": 2 * tp / (2 * tp + fp + fn) if tp else (0.0 if P else None),
            "files": {"drone": ftp + ffn, "detected": ftp, "clean": ffp + ftn, "false": ffp}, "clean_seconds": neg_s, "fa_events": events,
            "fa_per_hour": events / neg_s * 3600 if neg_s else None, "fa_per_hour_max": ub / neg_s * 3600 if neg_s else None,
            "groups": [{"by": k[0], "name": k[1], "files": v["files"], "file_alarms": v["file_alarms"], "windows": v["win"], "window_alarms": v["win_alarms"],
                        "truth": v["truth"], "median_peak": sorted(v["peak"])[len(v["peak"]) // 2]} for k, v in sorted(grp.items(), key=lambda q: (q[0][0], -q[1]["truth"], q[0][1]))]}


def sweep(res, p, grid=(1, 3, 5, 8, 12, 18, 25, 35, 50, 70, 100, 150, 200)):
    out = []
    for g in grid:
        m = metrics(res, p, g)
        out.append({"min_score": g, "detection": m["detection"], "false_alarm": m["false_alarm"], "balanced": m["balanced"], "fa_events": m["fa_events"]})
    return out


def run_batch(ids, params, seconds=0, workers=2, on_result=None, should_stop=lambda: False, over=None, truth=None):
    res = []
    with ProcessPoolExecutor(max_workers=max(1, workers)) as ex:
        fs = [ex.submit(job, (i, params, seconds, over or {}, (truth or {}).get(i))) for i in ids]
        for f in as_completed(fs):
            if should_stop():
                for q in fs:
                    q.cancel()
                break
            if f.cancelled():
                continue
            r = f.result()
            res.append(r)
            if on_result:
                on_result(r)
    return res


def save_csv(res, path):
    with open(path, "w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(["recording", "truth", "drone", "mode", "interference", "alarm", "windows", "windows_alarmed", "peak_score", "decoded_ids", "error"])
        for r in sorted(res, key=lambda q: q["name"]):
            ws = r.get("windows", [])
            w.writerow([r["id"], r["truth"], r["drone"], r["mode"], r["interference"], r.get("alarm"), len(ws), sum(x[5] for x in ws), r.get("peak"),
                        "; ".join(i["key"] for i in r.get("ids", [])), r.get("error", "")])
