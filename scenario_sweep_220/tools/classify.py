"""Label each failed route with a cause from its result and planner log (runs/<name>/viz/*/nmpc.jsonl).

Collisions: the plan chosen in the 2 s before the first sudden speed change (the impact), and whether a commitment was
forced then. Stuck (watchdog at rest): what the planner's notes say most while the car stood. Writes causes.json.
"""
import collections, glob, json, os

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
runs = {x["route"]: x for x in json.load(open(f"{root}/runs.json"))}


def plans(name):
    f = glob.glob(f"{root}/runs/{name}/viz/*/nmpc.jsonl")
    if not f:
        return []
    rows = []
    for line in open(f[0]):
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return rows


def impact(rows):
    """The first tick the speed jumps or drops by over 1 m/s in a tick, or the measured acceleration passes 10 m/s^2
    (a hit), after the start."""
    for a, b in zip(rows, rows[1:]):
        if b["t"] > 1.0 and (abs(b["v"] - a["v"]) > 1.0 or abs(b.get("a", 0.0)) > 10.0):
            return b["t"]
    return None


def note_kind(n):
    for key in ("cross: no stopping", "merge: no stopping", "blocker: oncoming traffic", "blocker: left lane seen only",
                "blocker: traffic in the", "blocker: SimLingo asks", "peek:", "cross: no gap clear", "cross: clear",
                "merge: no gap clear", "merge: clear", "stop sign", "crosser in the lane", "cut-in", "blocker at s"):
        if n.startswith(key):
            return key
    return n.split(":")[0][:30]


out = {}
for r, d in sorted(runs.items()):
    if d.get("score") == 100.0:
        continue
    rows = plans(d["name"])
    planned = [x for x in rows if x.get("asked") is not None]
    inf = [k for k in d.get("infractions", {}) if k != "min_speed_infractions"]
    status = d.get("status", "no result")
    c = {"route": r, "type": d["type"], "score": d.get("score", 0.0), "route_pct": d.get("route_pct", 0.0),
         "status": status, "infractions": inf}
    if not rows:
        c["cause"] = "no log (hang or crash)"
    elif any(k.startswith("collisions") for k in inf):
        t = impact(rows)
        before = [x for x in planned if t is not None and t - 2.0 <= x["t"] <= t]
        labels = collections.Counter(x["label"].split(":")[0] for x in before)
        forced = any(n.startswith(("cross: no stopping", "merge: no stopping")) for x in before for n in x["notes"])
        who = ("pedestrian" if "collisions_pedestrian" in inf else "vehicle" if "collisions_vehicle" in inf else "layout")
        c.update(impact_t=t, labels=dict(labels), forced_commit=forced,
                 cause=f"collision ({who}) on {labels.most_common(1)[0][0] if labels else '?'}" + (" after forced commit" if forced else ""))
    elif "at rest" in status or "simulation time" in status:
        still = [x for x in planned if x["v"] < 0.3]
        kinds = collections.Counter(note_kind(n) for x in still for n in x["notes"])
        top = [k for k, _ in kinds.most_common(4)]
        why = next((k for k in top if k.startswith(("blocker:", "peek", "cross: no gap", "merge: no gap", "cross: clear", "merge: clear", "stop sign"))), None)
        intent_stop = sum(1 for x in still if x.get("intent") and x["intent"][2]) / max(1, len(still))
        c.update(at_rest_s=round(0.2 * len(still), 1), top_notes=dict(kinds.most_common(4)), simlingo_stop=round(intent_stop, 2),
                 cause=("stuck: " + (why or ("SimLingo asks to stop" if intent_stop > 0.5 else "no note")))
                 + (" (out of time)" if "simulation time" in status else ""))
    else:
        c["cause"] = ", ".join(inf) if inf else status
    out[r] = c
json.dump(out, open(f"{root}/causes.json", "w"), indent=1)
for k, v in collections.Counter(c["cause"] for c in out.values()).most_common():
    print(f"{v:3d}  {k}")
