"""Replay PDM-Lite's two-way overtake check (autopilot.py is_overtaking_path_clear) on our logs: for each plan the car
stood waiting behind a blocker, would PDM-Lite's rule have said the way round was clear? Scene actor rows:
[id, kind, parked, s (from the car, along the path), e (left +), length, width, speed, stays_out]."""
import glob, json, sys

A_MAX = 3.5  # our car's launch [m/s^2], for the time to cover a distance from rest (PDM-Lite: compute_min_time_for_distance)


def time_for(dist, v_top, v0):
    t, v, d = 0.0, v0, 0.0
    while d < dist and t < 60:
        v = min(v_top, v + A_MAX * 0.05); d += v * 0.05; t += 0.05
    return t


for name in sys.argv[1:]:
    f = glob.glob(f"runs/{name}/viz/*/nmpc.jsonl")[0]
    rows = [json.loads(l) for l in open(f)]
    rows = [r for r in rows if r.get("asked") is not None and r["v"] < 0.3 and r["t"] > 5]
    clear = total = 0
    first_clear = None
    for r in rows:
        acts = r["scene"]["actors"]
        blk = [a for a in acts if a[2] and abs(a[4]) < 2.0 and 0 < a[3] < 45]  # parked, in our lane, ahead
        if not blk:
            continue
        total += 1
        to = max(a[3] + 0.5 * a[5] for a in blk)  # the far end of the blockers (PDM-Lite's add_after 0)
        ego_time = time_for(to + 4.9 + 10.0, 50 / 3.6, r["v"])
        ok = True
        for a in acts:
            if a[2] or not (2.0 < a[4] < 6.0) or a[7] < 0.5:  # moving, in the lane on the left
                continue
            if a[3] - 0.5 * a[5] < to:  # already level with or past the end: blocking the way round
                if a[3] + 0.5 * a[5] > -2.5:
                    ok = False
                continue
            if (a[3] - 0.5 * a[5] - to) / max(1.0, a[7]) < ego_time + 0.2:
                ok = False
        clear += ok
        if ok and first_clear is None:
            first_clear = r["t"]
    print(f"{name:30s} standing plans with a blocker {total:4d}; PDM-Lite clear in {clear:4d}; first at {first_clear}")
