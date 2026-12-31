"""Driving score and success rate by Bench2Drive's rule (tools/merge_route_json.py) from runs.json: a route succeeds
when its status is Completed or Perfect and it has no infraction other than min_speed_infractions. A route with no
result counts 0. Prints the totals, per-type success and the failures; writes official.json."""
import collections, json, os
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
runs = json.load(open(f"{root}/runs.json"))
def ok(d):
    return d.get("status") in ("Completed", "Perfect") and not [k for k in d.get("infractions", {}) if k != "min_speed_infractions"]
ds = sum(d.get("score", 0.0) for d in runs) / len(runs)
npass = sum(ok(d) for d in runs)
bytype = collections.defaultdict(list)
for d in runs: bytype[d["type"]].append(ok(d))
fails = [dict(route=d["route"], type=d["type"], score=d.get("score"), status=d.get("status", "no result"),
              infractions=sorted(k for k in d.get("infractions", {}) if k != "min_speed_infractions")) for d in runs if not ok(d)]
out = dict(driving_score=round(ds, 2), passed=npass, success=round(100 * npass / len(runs), 1),
           with_penalty=sum(1 for d in runs if ok(d) is False and d.get("status") in ("Completed", "Perfect")),
           mean_route=round(sum(d.get("route_pct", 0.0) for d in runs) / len(runs), 1),
           bytype={t: sum(v) for t, v in bytype.items()}, failures=fails)
json.dump(out, open(f"{root}/official.json", "w"), indent=1)
print(f"driving score {ds:.2f}, success {npass}/{len(runs)} = {100*npass/len(runs):.1f} %, mean route {out['mean_route']} %")
for f in fails: print(f["route"], f["type"], f["score"], f["status"][:50], f["infractions"])
