"""G0: v1 2D sim with heartbeat failure detection and a fair sweep baseline (PREREG.md, G0 entry).

    python3 g0.py --seeds 100            # writes runs/g0.json
    python3 g0.py --gif 17               # replay GIF of one lost-drone run, both arms
"""
import argparse, json, os, random, statistics as st, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import sim as v1          # noqa: E402
import allocators as A    # noqa: E402

T_UNKNOWN, T_RELEASE = 5, 15
T_MAX = 2000
LOSE = (1, 80)
DROPOUT = (1, 80, 120)   # drone, silent from, back at


def run(seed, mode, scen='lost', takeover='append', n_drones=4, n_targets=6, record=False):
    """mode 'sweep' or 'adaptive'; scen 'nominal', 'lost' or 'dropout'."""
    b = v1.Building(seed)
    rng = random.Random(seed + 1000)
    interior = [(x, y) for (x, y) in b.free if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in b.rooms)]
    targets = set(rng.sample(interior, n_targets))       # same targets as v1
    pos = [(1, 1)] * n_drones
    alive = [True] * n_drones
    seen = np.zeros((b.H, b.W), bool)                     # shared map
    buf = {i: set() for i in range(n_drones)}             # observations not yet shared (dropout)
    found = set()
    last_hb = [0] * n_drones
    released = [False] * n_drones                         # work of drone i handed to others
    plan_hb = None                                        # each drone's plan as last broadcast
    nR = len(b.rooms)
    order = []
    for j in range(nR // 4):
        row = list(range(j * 4, (j + 1) * 4)); order += row if j % 2 == 0 else row[::-1]
    blocks = [order[k * nR // n_drones:(k + 1) * nR // n_drones] for k in range(n_drones)]
    plan = [[w for r in blk for w in b.lawnmower(r)] for blk in blocks]
    assign = [None] * n_drones
    plan_hb = [list(p) for p in plan]
    frames = []
    events = []

    def silent(i, t):
        if scen == 'lost': return i == LOSE[0] and t >= LOSE[1]
        if scen == 'dropout': return i == DROPOUT[0] and DROPOUT[1] <= t < DROPOUT[2]
        return False

    def known_seen(i):
        if not buf[i]: return seen
        s = seen.copy()
        for (x, y) in buf[i]: s[y, x] = True
        return s

    def useful(w, s):
        return any(not s[y, x] for (x, y) in b.visible(w))

    for t in range(T_MAX):
        if scen == 'lost' and t == LOSE[1]: alive[LOSE[0]] = False
        for i in range(n_drones):
            if not alive[i]: continue
            for (x, y) in b.visible(pos[i]):
                if (x, y) in targets: found.add((x, y))   # target position is recorded by the drone
                if silent(i, t): buf[i].add((x, y))
                else: seen[y, x] = True
            if not silent(i, t):
                if buf[i]:
                    for (x, y) in buf[i]: seen[y, x] = True
                    buf[i].clear()
                last_hb[i] = t
                plan_hb[i] = list(plan[i])
                if released[i]:   # back in range after its work was reassigned: drop duplicate claims
                    released[i] = False
                    if mode == 'adaptive':
                        if any(assign[j] == assign[i] for j in range(n_drones) if j != i and not released[j]):
                            assign[i] = None
                    else:
                        others = {w for j in range(n_drones) if j != i for w in plan[j]}
                        plan[i] = [w for w in plan[i] if w not in others]
                    events.append((t, f'drone {i} back in range, duplicate claims dropped'))
        # a found target only counts once it is reported over the radio
        reported = {c for c in found if seen[c[1], c[0]]}
        if record and (t % 2 == 0 or len(reported) == n_targets):
            frames.append((t, list(pos), list(alive), seen.copy(), set(reported), list(assign),
                           [t - last_hb[i] >= T_UNKNOWN for i in range(n_drones)]))
        if len(reported) == n_targets:
            return dict(time=t, found=len(reported), frames=frames, b=b, targets=targets, events=events)
        # heartbeat timeouts, seen from the survivors
        for j in range(n_drones):
            if not released[j] and t - last_hb[j] >= T_RELEASE:
                released[j] = True
                events.append((t, f'drone {j} silent {T_RELEASE} steps, work released'))
                if mode == 'sweep':
                    rem = [w for w in plan_hb[j] if useful(w, seen)]   # survivors' copy of j's plan; j itself keeps flying if alive
                    cand = [i for i in range(n_drones) if i != j and t - last_hb[i] < T_UNKNOWN]
                    if rem and cand:
                        k = min(cand, key=lambda i: b.dist_from(rem[0])[pos[i][1], pos[i][0]])
                        plan[k] = plan[k] + rem if takeover == 'append' else rem + plan[k]
                        events.append((t, f'drone {k} takes over {len(rem)} waypoints ({takeover})'))
        for i in range(n_drones):
            if not alive[i]: continue
            s = known_seen(i)
            if mode == 'sweep':
                while plan[i] and (plan[i][0] == pos[i] or not useful(plan[i][0], s)):
                    plan[i].pop(0)
                if plan[i]: pos[i] = b.step_toward(pos[i], plan[i][0])
                continue
            unseen = lambda r: [(x, y) for (x, y) in b.free if b.room_of[y, x] == r and not s[y, x]]
            if assign[i] is not None and not unseen(assign[i]): assign[i] = None
            if assign[i] is None:
                left = {r: len(unseen(r)) for r in range(nR)}
                left = {r: n for r, n in left.items() if n > 0}
                if not left: continue
                ctr = {r: ((b.rooms[r][0] + b.rooms[r][2]) // 2, (b.rooms[r][1] + b.rooms[r][3]) // 2) for r in left}
                claimed = {j: assign[j] for j in range(n_drones) if j != i and not released[j] and assign[j] is not None}
                state = dict(drone=i, pos=pos[i], t=t, rooms_left=left, room_centers=ctr, claimed=claimed,
                             dist={r: int(b.dist_from(ctr[r])[pos[i][1], pos[i][0]]) for r in left})
                assign[i] = A.greedy(state)
            wps = [w for w in b.lawnmower(assign[i]) if useful(w, s)]
            if wps:
                goal = min(wps, key=lambda w: b.dist_from(w)[pos[i][1], pos[i][0]])
            else:
                cells = unseen(assign[i])
                goal = min(cells, key=lambda c: b.dist_from(c)[pos[i][1], pos[i][0]])
            pos[i] = b.step_toward(pos[i], goal)
    return dict(time=None, found=len({c for c in found if seen[c[1], c[0]]}), frames=frames, b=b, targets=targets, events=events)


ARMS = [('sweep_append', dict(mode='sweep', takeover='append')),
        ('sweep_insert', dict(mode='sweep', takeover='insert')),
        ('adaptive', dict(mode='adaptive'))]


def one(seed):
    out = {}
    for name, kw in ARMS:
        for scen in ('nominal', 'lost', 'dropout'):
            r = run(seed, scen=scen, **kw)
            out[f'{name}/{scen}'] = r['time']
    return seed, out


def med(xs):
    return st.median([T_MAX if x is None else x for x in xs])


def gif(seed, scen, base, path):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    COL = ['#d62728', '#1f77b4', '#2ca02c', '#9467bd']
    runs = [(f'Preprogrammed sweep + takeover ({base.split("_")[1]})', run(seed, 'sweep', scen, base.split('_')[1], record=True)),
            ('Adaptive (greedy rooms)', run(seed, 'adaptive', scen, record=True))]
    b = runs[0][1]['b']
    ends = [r['time'] for _, r in runs if r['time'] is not None]
    n = min(max(len(r['frames']) for _, r in runs), (max(ends) if ends else 400) // 2 + 25)
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.9))
    def draw(k):
        for ax, (name, r) in zip(axs, runs):
            ax.clear(); t, pos, alive, seen, rep, _, unk = r['frames'][min(k, len(r['frames']) - 1)]
            img = np.ones((b.H, b.W, 3)); img[b.wall] = 0.15; img[(~b.wall) & ~seen] = 0.78
            ax.imshow(img, interpolation='nearest')
            for (x, y) in r['targets']:
                ax.plot(x, y, marker='*', ms=11, color='gold' if (x, y) in rep else '#555', mec='k', mew=0.5)
            for i, (x, y) in enumerate(pos):
                ax.plot(x, y, 'x' if not alive[i] else 'o', color=COL[i], ms=7, mec='k', alpha=0.4 if unk[i] else 1)
            done = f"all reported at step {r['time']}" if r['time'] is not None and t >= r['time'] else f"step {t}, reported {len(rep)}/{len(r['targets'])}"
            ax.set_title(f"{name}\n{done}", fontsize=9); ax.set_xticks([]); ax.set_yticks([])
    FuncAnimation(fig, draw, frames=n, interval=60).save(path, writer=PillowWriter(fps=16)); plt.close(fig)
    # also one still per arm at the timeout + 20 steps, for checking by eye
    return [(name, r['time'], r['events']) for name, r in runs]


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--seeds', type=int, default=100)
    ap.add_argument('--gif', type=int, default=None); ap.add_argument('--scen', default='lost'); ap.add_argument('--base', default='sweep_append')
    a = ap.parse_args()
    os.makedirs(os.path.join(HERE, 'runs'), exist_ok=True)
    if a.gif is not None:
        print(gif(a.gif, a.scen, a.base, os.path.join(HERE, 'runs', f'g0_seed{a.gif}_{a.scen}.gif')))
        sys.exit()
    with ProcessPoolExecutor(6) as ex:
        res = dict(ex.map(one, range(a.seeds)))
    keys = list(res[0])
    summ = {k: dict(median=med([res[s][k] for s in res]), all_found=sum(res[s][k] is not None for s in res)) for k in keys}
    base = min(('sweep_append', 'sweep_insert'), key=lambda n: summ[f'{n}/lost']['median'])
    paired = {}
    for scen in ('nominal', 'lost', 'dropout'):
        sw = [T_MAX if res[s][f'{base}/{scen}'] is None else res[s][f'{base}/{scen}'] for s in res]
        ad = [T_MAX if res[s][f'adaptive/{scen}'] is None else res[s][f'adaptive/{scen}'] for s in res]
        paired[scen] = dict(adaptive_faster=sum(x < y for x, y in zip(ad, sw)), ties=sum(x == y for x, y in zip(ad, sw)),
                            median_saving=st.median([y - x for x, y in zip(ad, sw)]))
    bar = summ['adaptive/lost']['median'] < summ[f'{base}/lost']['median']
    out = dict(seeds=a.seeds, baseline=base, summary=summ, paired_vs_baseline=paired, G0_bar_met=bar, per_seed=res)
    json.dump(out, open(os.path.join(HERE, 'runs', 'g0.json'), 'w'), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != 'per_seed'}, indent=1))
