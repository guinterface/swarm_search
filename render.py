"""Side-by-side GIF of one seed (sweep vs adaptive) and the results plot.
Usage: python3 render.py --seed 7 [--lose]"""
import argparse, json
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import sim, allocators as A

COL = ['#d62728', '#1f77b4', '#2ca02c', '#9467bd']


def gif(seed, lose, path):
    lo = (1, 80) if lose else None
    runs = [('Fixed preplanned sweep', sim.run(seed, 'sweep', lose=lo, record=True)),
            ('Adaptive room assignment', sim.run(seed, 'adaptive', allocator=A.greedy, lose=lo, record=True))]
    b = runs[0][1]['b']; n = max(len(r['frames']) for _, r in runs)
    ends = [r['time'] for _, r in runs if r['time'] is not None]
    n = min(n, max(ends) // 2 + 25)  # stop shortly after the last finisher; a failed sweep just shows its final state
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.9))
    def draw(k):
        for ax, (name, r) in zip(axs, runs):
            ax.clear(); fr = r['frames'][min(k, len(r['frames']) - 1)]
            t, pos, alive, seen, found, _ = fr
            img = np.ones((b.H, b.W, 3)); img[b.wall] = 0.15; img[(~b.wall) & ~seen] = 0.78
            ax.imshow(img, interpolation='nearest')
            for (x, y) in r['targets']:
                ax.plot(x, y, marker='*', ms=11, color='gold' if (x, y) in found else '#555', mec='k', mew=0.5)
            for i, (x, y) in enumerate(pos):
                ax.plot(x, y, 'o' if alive[i] else 'x', color=COL[i], ms=7, mec='k')
            done = f"all found at step {r['time']}" if r['time'] is not None and t >= r['time'] else f"step {t}, found {len(found)}/{len(r['targets'])}"
            ax.set_title(f"{name}\n{done}", fontsize=9); ax.set_xticks([]); ax.set_yticks([])
    anim = FuncAnimation(fig, draw, frames=n, interval=60)
    anim.save(path, writer=PillowWriter(fps=16)); plt.close(fig)


def plot(path):
    d = json.load(open('results/results.json'))
    ps = d['per_seed']; fig, axs = plt.subplots(1, 2, figsize=(9, 3.6))
    for ax, scen, title in [(axs[0], 'normal', 'All 4 drones fly'), (axs[1], 'drone_lost', 'One drone lost at step 80')]:
        sw = [v[f'sweep/{scen}']['time'] for v in ps.values()]; gr = [v[f'greedy/{scen}']['time'] for v in ps.values()]
        cap = 2000
        ax.hist([t for t in sw if t is not None], bins=20, alpha=0.6, label=f"sweep ({sum(t is not None for t in sw)}/100 found all)")
        ax.hist([t for t in gr if t is not None], bins=20, alpha=0.6, label=f"adaptive ({sum(t is not None for t in gr)}/100 found all)")
        ax.set_title(title, fontsize=10); ax.set_xlabel('steps until every target was seen'); ax.legend(fontsize=8)
    axs[0].set_ylabel('runs (of 100 buildings)')
    fig.tight_layout(); fig.savefig(path, dpi=140); plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--seed', type=int, default=0); ap.add_argument('--lose', action='store_true')
    a = ap.parse_args()
    gif(a.seed, a.lose, f"results/demo_seed{a.seed}{'_lost' if a.lose else ''}.gif")
    plot('results/times.png')
