"""Evaluate the official G2 run against PREREG revision A bars.
    python3 eval_g2.py runs/g2_official.json
"""
import json, sys, statistics as st
d = json.load(open(sys.argv[1])); rows = d['rows']; LIM = 180.0; TEND = 600.0
def times(arm, scen): return {r['seed']: r['time'] for r in rows if r['arm'] == arm and r['scen'] == scen}
def tt(t): return TEND if t is None else t
out = {}
for scen in ['nominal', 'lost', 'changed', 'changed+lost', 'radio', 'lost+radio']:
    g, s = times('greedy', scen), times('sweep', scen)
    if not g: continue
    seeds = sorted(set(g) & set(s))
    mg, ms = st.median(tt(g[k]) for k in seeds), st.median(tt(s[k]) for k in seeds)
    fg = sum(g[k] is not None and g[k] <= LIM for k in seeds); fs = sum(s[k] is not None and s[k] <= LIM for k in seeds)
    wins = sum(tt(g[k]) < tt(s[k]) for k in seeds)
    ratio = st.median(tt(s[k]) / tt(g[k]) for k in seeds)
    out[scen] = dict(n=len(seeds), greedy_median=mg, sweep_median=ms, greedy_found180=fg, sweep_found180=fs,
                     greedy_complete=sum(g[k] is not None for k in seeds), sweep_complete=sum(s[k] is not None for k in seeds),
                     greedy_faster_on=wins, median_paired_ratio_sweep_over_greedy=round(ratio, 2),
                     contacts_greedy=sum(r['wall_contacts'] for r in rows if r['arm'] == 'greedy' and r['scen'] == scen),
                     contacts_sweep=sum(r['wall_contacts'] for r in rows if r['arm'] == 'sweep' and r['scen'] == scen))
bars = {}
for k, scen in [('1 changed', 'changed'), ('2 changed+lost', 'changed+lost')]:
    o = out[scen]; bars[k] = dict(median_lower=o['greedy_median'] < o['sweep_median'], found_ge=o['greedy_found180'] >= o['sweep_found180'])
    bars[k]['met'] = all(bars[k].values())
bars['3 lost'] = dict(complete=out['lost']['greedy_complete'], met=out['lost']['greedy_complete'] >= 48)
closed = [len([c for c in r.get('changes', []) if 'close' in str(c)]) for r in rows if r['arm'] == 'greedy' and r['scen'] == 'changed']
print(json.dumps(dict(scenarios=out, bars=bars, changes_sample=[r.get('changes') for r in rows if r['scen']=='changed'][:2]), indent=1))
