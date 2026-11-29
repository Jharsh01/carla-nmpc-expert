import json,re,glob,os,collections
sw={x['route']:x for x in json.load(open('scenario_sweep_220/runs.json'))}
rep=open('scenario_sweep_220/report.md').read()
sec=rep.split('\n## By scenario type\n')[1].split('## The 73')[0]
pdm={}
for l in sec.splitlines():
    c=[x.strip() for x in l.strip('|').split('|')]
    if len(c)==6 and c[0] not in('Type','---') and not c[0].startswith('-'):
        pdm[c[0]]=(c[3],c[4])
# latest default-code test run per route (after 25 Nov 18:00, excluding the ASSUME_UNSEEN=0 trial)
new={}
for f in glob.glob('results/pdmgap/r*_*.log'):
    m=re.match(r'r(\d+)_(\w+)\.log',os.path.basename(f))
    if not m or 'unseen' in m.group(2): continue
    t=os.path.getmtime(f)
    if t<__import__('time').mktime((2026,11,25,18,0,0,0,0,-1)): continue
    s=re.sub(r'\x1b\[[0-9;]*m','',open(f).read())
    mm=[x[1] for x in re.findall(r'(Completed|Failed).*?: score ([\d.]+), route',s)]
    if not mm: mm=re.findall(r'1 routes: driving score ([\d.]+)',s)  # no result line, but a merged score (route 114 fix27b)
    if not mm: continue
    r=int(m.group(1))
    if r not in new or new[r][0]<t: new[r]=(t,float(mm[-1]),m.group(2))
types=collections.OrderedDict()
for r,x in sorted(sw.items()):
    types.setdefault(x['type'],[]).append(r)
rows=[]
for ty,rs in types.items():
    old=[sw[r].get('score',0.0) or 0.0 for r in rs]
    cur=[new[r][1] if r in new else (sw[r].get('score',0.0) or 0.0) for r in rs]
    fails=[r for r,c in zip(rs,cur) if c<100]
    changed=[f"{r}: {o:g}→{c:g}" for r,o,c in zip(rs,old,cur) if r in new and o!=c]
    rows.append((sum(cur)/len(rs),ty,sum(old)/len(rs),sum(o==100 for o in old),sum(c==100 for c in cur),len(rs),fails,changed))
rows.sort()
allold=[sw[r].get('score',0.0) or 0.0 for r in sw]; allcur=[new[r][1] if r in new else (sw[r].get('score',0.0) or 0.0) for r in sw]
print(f"ALL {sum(allold)/220:.1f} -> {sum(allcur)/220:.1f}; pass {sum(o==100 for o in allold)} -> {sum(c==100 for c in allcur)}")
print("| Type | Sweep 25 Nov | Now | Passed (sweep → now) | PDM-Lite | PDM passed | Still failing | Changed by the test runs (26-28 Nov) |")
print("|---|---|---|---|---|---|---|---|")
for cur,ty,old,po,pc,n,fails,ch in rows:
    d=cur-old
    now=f"**{cur:.1f}** (+{d:.1f})" if d>0.05 else (f"**{cur:.1f}** ({d:.1f})" if d<-0.05 else f"{cur:.1f}")
    print(f"| {ty} | {old:.1f} | {now} | {po}/{n} → {pc}/{n} | {pdm[ty][0]} | {pdm[ty][1]} | {', '.join(map(str,fails)) or '—'} | {'; '.join(ch) or ''} |")
print(sorted((r,v[1],v[2]) for r,v in new.items()))
