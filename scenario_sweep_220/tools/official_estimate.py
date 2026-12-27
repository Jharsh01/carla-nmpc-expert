"""The estimate over the 220 routes by Bench2Drive's own success rule (tools/merge_route_json.py): status Completed
or Perfect and no infraction but min_speed_infractions; route_dev too fails a route. Per route the latest test run
in results/pdmgap (its res/*.json record), else the 25 Nov sweep (scenario_sweep_220/runs.json)."""
import glob, json, os, re, time

sw = {x['route']: x for x in json.load(open('scenario_sweep_220/runs.json'))}
cut = time.mktime((2026, 11, 25, 18, 0, 0, 0, 0, -1))
latest = {}
for d in glob.glob('results/pdmgap/r*_*/res/bench2drive_*.json'):
    m = re.match(r'results/pdmgap/r(\d+)_(\w+)/res/bench2drive_\d+\.json', d)
    if not m or 'unseen' in m.group(2):
        continue
    t = os.path.getmtime(d)
    if t < cut:
        continue
    try:
        rec = json.load(open(d))['_checkpoint']['records'][0]
    except (ValueError, KeyError, IndexError):
        continue
    r = int(m.group(1))
    if r not in latest or latest[r][0] < t:
        latest[r] = (t, rec, m.group(2))


def ok(status, infractions):
    return status in ('Completed', 'Perfect') and not any(v for k, v in infractions.items() if k != 'min_speed_infractions')


rows = []
for r, x in sorted(sw.items()):
    if r in latest:
        _, rec, tag = latest[r]
        rows.append((r, x['type'], rec['scores']['score_composed'], ok(rec['status'], rec['infractions']), tag,
                     [k for k, v in rec['infractions'].items() if v and k != 'min_speed_infractions']))
    else:
        rows.append((r, x['type'], x.get('score') or 0.0, ok(x['status'], x['infractions'] or {}), 'sweep',
                     [k for k, v in (x['infractions'] or {}).items() if v and k != 'min_speed_infractions']))
ds = sum(r[2] for r in rows) / 220
n = sum(r[3] for r in rows)
print(f'driving score {ds:.2f}, success {n}/220 = {100 * n / 220:.1f} %')
print('failing:', ' '.join(f'{r[0]}({r[2]:.0f},{"/".join(r[5]) or "-"})' for r in rows if not r[3]))
