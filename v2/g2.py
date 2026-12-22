"""Batch runner for G2. Development uses seeds 0-99; the pre-registered evaluation uses seeds 100-149.

    python3 g2.py --seeds 0 6 --arms greedy sweep --scens nominal lost --out runs/dev_batch.json
"""
import argparse, json, os, statistics as st
from concurrent.futures import ProcessPoolExecutor
import search3d as S

HERE = os.path.dirname(os.path.abspath(__file__))


def job(args):
    seed, arm, scen, rec = args
    llm = None
    if arm in ('llm', 'llm_claude'):
        import planner_llm
        llm = planner_llm.make(backend='claude' if arm == 'llm_claude' else 'codex')
    R = S.Run(seed, arm, scen, record=rec, llm=llm)
    try:
        r = R.run()
    except Exception as e:
        if type(e).__name__ != 'QuotaError': raise
        return dict(seed=seed, arm=arm, scen=scen, invalid='codex usage limit')
    if rec:
        R.save(os.path.join(os.environ.get('REC_DIR', os.path.join(HERE, 'runs', 'rec')), f'{seed}_{arm}_{scen}.npz'), r)
    return r


def summarize(rows, arms, scens):
    out = {}
    for scen in scens:
        for arm in arms:
            rs = [r for r in rows if r['arm'] == arm and r['scen'] == scen]
            if not rs: continue
            ts = [S.T_END if r['time'] is None else r['time'] for r in rs]
            out[f'{arm}/{scen}'] = dict(n=len(rs), median=st.median(ts), complete=sum(r['time'] is not None for r in rs),
                                        contacts=sum(r['wall_contacts'] for r in rs),
                                        err_mean=round(st.mean([r['err_mean'] for r in rs if r['err_mean'] is not None]), 3),
                                        err_max=max(r['err_max'] or 0 for r in rs))
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, nargs=2, default=[0, 6])
    ap.add_argument('--arms', nargs='+', default=['greedy', 'sweep']); ap.add_argument('--scens', nargs='+', default=['nominal'])
    ap.add_argument('--out', default='runs/dev_batch.json'); ap.add_argument('--record', action='store_true')
    ap.add_argument('--procs', type=int, default=6)
    ap.add_argument('--record-first', type=int, default=10**6, help='record trajectories only for the first N seeds')
    ap.add_argument('--partial', default=None, help='append each finished run as one JSON line here (and resume from it)')
    ap.add_argument('--mirror', default=None, help='copy the partial file here after each run')
    a = ap.parse_args()
    os.makedirs(os.path.join(HERE, 'runs', 'rec'), exist_ok=True)
    jobs = [(s, arm, scen, a.record and s < a.seeds[0] + a.record_first) for s in range(*a.seeds) for arm in a.arms for scen in a.scens]
    done = []
    if a.partial and os.path.exists(a.partial):
        done = [json.loads(l) for l in open(a.partial) if l.strip()]
    have = {(r['seed'], r['arm'], r['scen']) for r in done}
    todo = [j for j in jobs if (j[0], j[1], j[2]) not in have]
    print(f'{len(done)} runs already done, {len(todo)} to run', flush=True)
    rows = list(done)
    from concurrent.futures import as_completed
    import shutil
    with ProcessPoolExecutor(a.procs) as ex:
        futs = [ex.submit(job, j) for j in todo]
        for f in as_completed(futs):
            r = f.result()
            if r.get('invalid'):
                print('void', r['seed'], r['arm'], r['scen'], r['invalid'], flush=True); continue
            rows.append(r)
            print('done', r['seed'], r['arm'], r['scen'], r['time'], flush=True)
            if a.partial:
                with open(a.partial, 'a') as fh: fh.write(json.dumps(r, default=str) + '\n')
                if a.mirror:
                    try: shutil.copy(a.partial, a.mirror)
                    except OSError as e: print('mirror failed', e, flush=True)
    rows.sort(key=lambda r: (r['seed'], r['arm'], r['scen']))
    summ = summarize(rows, a.arms, a.scens)
    LIM = 180.0
    for k, v in summ.items():
        arm, scen = k.split('/')
        v['found_by_180s'] = sum(r['time'] is not None and r['time'] <= LIM for r in rows if r['arm'] == arm and r['scen'] == scen)
    json.dump(dict(seeds=a.seeds, summary=summ, rows=rows), open(os.path.join(HERE, a.out), 'w'), indent=1, default=str)
    print(json.dumps(summ, indent=1))
    for s in range(*a.seeds):
        print(s, {f"{r['arm']}/{r['scen']}": r['time'] for r in rows if r['seed'] == s})
