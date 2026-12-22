"""Evaluate the G3b bars (PREREG.md, G3b entry 2026-12-19 12:53).
llm rows: runs/g2_llm.json (seeds 100-109) + G3b rows (seeds 110-149, json or partial jsonl).
sweep and greedy rows: runs/g2_official.json, same seeds."""
import json, sys, statistics as st, os
HERE = os.path.dirname(os.path.abspath(__file__))
T_END, LIM = 600.0, 180.0

def load(p):
    if p.endswith('.jsonl'):
        return [json.loads(l) for l in open(p) if l.strip()]
    return json.load(open(p))['rows']

g3b = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'runs', 'g3b_partial.jsonl')
ARM = sys.argv[2] if len(sys.argv) > 2 else 'llm'     # 'llm_claude' for the Amendment 7 arm (seeds 100-149 all in the given file)
llm = ([r for r in load(os.path.join(HERE, 'runs', 'g2_llm.json')) if r['arm'] == 'llm'] if ARM == 'llm' else []) + [r for r in load(g3b) if r['arm'] == ARM]
for r in llm: r['arm'] = 'llm'
off = load(os.path.join(HERE, 'runs', 'g2_official.json'))
t = lambda r: T_END if r['time'] is None else r['time']
idx = {(r['seed'], r['arm'], r['scen']): r for r in off + llm}
partial = False
for scen in ('changed', 'changed+lost'):
    seeds = sorted({r['seed'] for r in llm if r['scen'] == scen})
    n = len(seeds); partial |= n < 50
    print(f'\n== {scen}: {n} buildings ({min(seeds)}-{max(seeds)})')
    res = {}
    for arm in ('llm', 'sweep', 'greedy'):
        rs = [idx[(s, arm, scen)] for s in seeds]
        res[arm] = rs
        print(f'  {arm:6s} median {st.median(map(t, rs)):6.1f}  found180 {sum(t(r) <= LIM for r in rs):2d}  complete {sum(r["time"] is not None for r in rs):2d}'
              f'  contacts {sum(r["wall_contacts"] for r in rs)}'
              + (f'  calls {sum(r["llm_calls"] or 0 for r in rs)} fallbacks {sum(r["llm_fallbacks"] or 0 for r in rs)}' if arm == 'llm' else ''))
    ml, ms = st.median(map(t, res['llm'])), st.median(map(t, res['sweep']))
    fl, fs = sum(t(r) <= LIM for r in res['llm']), sum(t(r) <= LIM for r in res['sweep'])
    wins_s = sum(t(a) < t(b) for a, b in zip(res['llm'], res['sweep']))
    wins_g = sum(t(a) < t(b) for a, b in zip(res['llm'], res['greedy']))
    print(f'  paired: llm faster than sweep in {wins_s}/{n}, than adaptive in {wins_g}/{n}; median reduction vs sweep {100*(1-ml/ms):.1f}%')
    print(f'  BAR ({scen}): median lower {ml < ms}, found180 >= {fl >= fs} -> {"MET" if ml < ms and fl >= fs else "NOT MET"}')
    if scen == 'changed+lost':
        print(f'  HEADLINE: >=20% lower {1-ml/ms >= 0.2}, faster in >=35/50 {wins_s >= 35} -> {"YES" if 1-ml/ms >= 0.2 and wins_s >= 35 and n == 50 else "NO"}')
if partial:
    print('\nPARTIAL: fewer than 50 buildings, no bar is judged.')
