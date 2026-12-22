"""Evaluate G2b (PREREG G2b entry + Amendment 5).  python3 eval_g2b.py runs/g2b_official.json"""
import json, sys, statistics as st
R = json.load(open(sys.argv[1]))['rows']; LIM = 180.0
tt = lambda x: 600.0 if x is None else x
SW = ['sweep', 'sweep_none', 'sweep_sched']; out = {}
for scen in ['lost+radio', 'radio', 'lost']:
    T = {a: {r['seed']: r['time'] for r in R if r['arm'] == a and r['scen'] == scen} for a in ['greedy'] + SW}
    row = {a: dict(median=st.median(tt(v) for v in T[a].values()), found180=sum(v is not None and v <= LIM for v in T[a].values()),
                   complete=sum(v is not None for v in T[a].values()),
                   contacts=sum(r['wall_contacts'] for r in R if r['arm'] == a and r['scen'] == scen)) for a in T}
    for a in SW: row[a]['greedy_faster_on'] = sum(tt(T['greedy'][s]) < tt(T[a][s]) for s in T[a])
    best = min(SW, key=lambda a: row[a]['median']); bestf = max(row[a]['found180'] for a in SW)
    row['bar'] = dict(median_lower_than_each=all(row['greedy']['median'] < row[a]['median'] for a in SW),
                      found_ge_each=all(row['greedy']['found180'] >= row[a]['found180'] for a in SW))
    row['bar']['met'] = all(row['bar'].values())
    if scen == 'lost+radio':
        row['headline'] = dict(found_margin=row['greedy']['found180'] - bestf,
                               median_cut=round(1 - row['greedy']['median'] / row[best]['median'], 3), best_sweep=best)
        row['headline']['met'] = row['headline']['found_margin'] >= 10 or row['headline']['median_cut'] >= 0.25
    out[scen] = row
print(json.dumps(out, indent=1))
