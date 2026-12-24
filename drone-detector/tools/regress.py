"""Guard against forgetting: scores the DEVELOPMENT recordings of a folder and compares with an earlier run.

    python tools/regress.py "D:\\Drone Datasets" baseline.json                  # on the old version
    python tools/regress.py "D:\\Drone Datasets" new.json --compare baseline.json

Exit code 1 means a drone recording that used to alarm no longer does, or a clean one now alarms.
It needs only dronedet, so it can be copied next to an older version to make the baseline."""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from dronedet import __version__, engine, iqio
from dronedet.params import Params


def score(folder):
    files = iqio.scan(folder)
    split = iqio.splits(files)
    dev = [f for f in files if split[f] == "dev"]
    out = {}
    for k, f in enumerate(dev):
        name = os.path.relpath(f, folder).replace("\\", "/")
        lab = iqio.label(f)
        r = engine.run(iqio.Source(f), Params())
        out[name] = {"truth": lab["truth"], "set": lab["set"], "alarm": r["alarm"],
                     "windows": len(r["windows"]), "alarmed": sum(w["alarm"] for w in r["windows"])}
        print(f"{k + 1}/{len(dev)} {'ALARM' if r['alarm'] else '-    '} {name}", flush=True)
    return out


def compare(old, new):
    """(worse, better, missing) recording names"""
    worse, better = [], []
    for name, a in old.items():
        b = new.get(name)
        if not b or a["truth"] is None:
            continue
        ra, rb = a["alarmed"] / max(1, a["windows"]), b["alarmed"] / max(1, b["windows"])
        d = (rb - ra) if a["truth"] else (ra - rb)
        if a["alarm"] != b["alarm"]:
            (better if b["alarm"] == bool(a["truth"]) else worse).append(name)
        elif abs(d) > 0.1:
            (better if d > 0 else worse).append(name)
    return worse, better, sorted(set(old) - set(new))


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("folder")
    a.add_argument("out")
    a.add_argument("--compare")
    q = a.parse_args()
    res = score(q.folder)
    if not res:
        sys.exit("No DroneDetect, NIST or RFUAV development recordings found in that folder. Nothing was checked.")
    with open(q.out, "w", encoding="utf8") as h:
        json.dump({"version": __version__, "results": res}, h, indent=1)
    print(f"\n{len(res)} development recordings scored with v{__version__}, saved to {q.out}")
    if q.compare:
        with open(q.compare, encoding="utf8") as h:
            old = json.load(h)
        worse, better, missing = compare(old["results"], res)
        for title, names in (("WORSE", worse), ("better", better), ("in the baseline but not scored now", missing)):
            print(f"\n{title} than v{old['version']}: {len(names)}" if title != "in the baseline but not scored now" else f"\n{title}: {len(names)}")
            for n in names:
                print("   ", n)
        sys.exit(1 if worse or missing else 0)
