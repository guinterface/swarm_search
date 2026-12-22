"""Evaluate sweep vs adaptive (greedy, and LLM on a subset). Writes results/results.json.
Usage: python3 run_eval.py --seeds 100 --llm-seeds 5"""
import argparse, json, os, statistics as st
from concurrent.futures import ProcessPoolExecutor
import sim, allocators as A

LOSE = (1, 80)  # drone 1 is lost at step 80 in the second scenario


def one(seed):
    out = {}
    for name, kw in [('sweep', dict(mode='sweep')), ('greedy', dict(mode='adaptive', allocator=A.greedy))]:
        for scen, lose in [('normal', None), ('drone_lost', LOSE)]:
            r = sim.run(seed, lose=lose, **kw)
            out[f'{name}/{scen}'] = dict(time=r['time'], found=r['found'])
    return seed, out


def summary(rows, key):
    ts = [r[key]['time'] for r in rows]
    done = [t for t in ts if t is not None]
    return dict(n=len(ts), all_found=len(done), median_time=st.median(done) if done else None,
                mean_time=round(st.mean(done), 1) if done else None)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--seeds', type=int, default=100); ap.add_argument('--llm-seeds', type=int, default=0)
    a = ap.parse_args()
    os.makedirs('results', exist_ok=True)
    with ProcessPoolExecutor(4) as ex:
        res = dict(ex.map(one, range(a.seeds)))
    rows = [res[s] for s in range(a.seeds)]
    keys = list(rows[0])
    out = dict(seeds=a.seeds, lose=LOSE, summary={k: summary(rows, k) for k in keys}, per_seed=res)
    # paired comparison on seeds where both finish
    for scen in ['normal', 'drone_lost']:
        pairs = [(r[f'sweep/{scen}']['time'], r[f'greedy/{scen}']['time']) for r in rows]
        both = [(s, g) for s, g in pairs if s is not None and g is not None]
        out[f'paired_{scen}'] = dict(n_both=len(both), greedy_faster=sum(g < s for s, g in both),
                                     median_saving=st.median([s - g for s, g in both]) if both else None)
    if a.llm_seeds:
        llm = {}
        for s in range(a.llm_seeds):
            for scen, lose in [('normal', None), ('drone_lost', LOSE)]:
                A.LOG.clear()
                r = sim.run(s, 'adaptive', allocator=A.llm, lose=lose)
                llm[f'{s}/{scen}'] = dict(time=r['time'], found=r['found'], calls=r['calls'],
                                          fallbacks=sum(l['fallback'] for l in A.LOG), log=list(A.LOG))
                print(s, scen, r['time'], 'sweep', res[s][f'sweep/{scen}']['time'], 'greedy', res[s][f'greedy/{scen}']['time'], 'fallbacks', llm[f'{s}/{scen}']['fallbacks'], flush=True)
        out['llm'] = llm
    json.dump(out, open('results/results.json', 'w'), indent=1, default=str)
    print(json.dumps(out['summary'], indent=1)); print(out['paired_normal'], out['paired_drone_lost'])
