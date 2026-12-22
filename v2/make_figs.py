"""README figures, all from logged runs (no hand-drawn data).

    python3 make_figs.py            -> media/fig_setup.png, fig_found_vs_time.png, fig_llm.png, fig_flight_152.png
    python3 make_figs.py --gif      -> also media/replay_152.gif (top view, building 152, short radio, one drone lost)
Sources: runs/g2b_official.json + runs/g2c_official.json (seeds 150-199), runs/g2_official.json + runs/g2_llm.json +
runs/g3b_partial.jsonl (seeds 100-149), runs/rec/*.npz (recorded flights)."""
import argparse, json, os
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import matplotlib.animation as anim
from figstyle import *
import world as W

HERE = os.path.dirname(os.path.abspath(__file__)); RUNS = os.path.join(HERE, 'runs'); OUT = os.path.join(HERE, 'media')
OP = W.cell_xy((1, 1))                       # operator at the entrance (search3d.Run.home[0])
LIM, T_END = 180.0, 600.0


def rows(name):
    p = os.path.join(RUNS, name)
    return [json.loads(l) for l in open(p) if l.strip()] if p.endswith('.jsonl') else json.load(open(p))['rows']


def tt(r):
    return T_END if r['time'] is None else r['time']


# ---------- building drawing ----------
def draw_building(ax, wall, plan=None, faded=False):
    H, Wd = wall.shape; ext = (0, Wd * W.CELL, 0, H * W.CELL)
    img = np.ones((H, Wd, 4)); img[..., 3] = 0
    img[wall] = [0.25, 0.25, 0.25, 1] if not faded else [0.55, 0.55, 0.55, 1]
    if plan is not None:
        img[wall & ~plan] = list(matplotlib.colors.to_rgb(VERM)) + [1]          # shut door (wall not on the plan)
        img[plan & ~wall] = list(matplotlib.colors.to_rgb(SKY)) + [1]           # opening the plan does not show
    ax.imshow(img, origin='lower', extent=ext, interpolation='nearest', zorder=1)
    ax.set_xlim(ext[0], ext[1]); ax.set_ylim(ext[2], ext[3]); ax.set_aspect('equal')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_xticks(range(0, int(ext[1]) + 1, 5)); ax.set_yticks(range(0, int(ext[3]) + 1, 5))


def load(seed, arm, scen):
    z = np.load(os.path.join(RUNS, 'rec', f'{seed}_{arm}_{scen}.npz'))
    res = json.loads(str(z['res']))
    t, rid = z['t'], z['rid'] if 'rid' in z.files else np.zeros(len(z['t']), int)
    found = np.full(len(z['txy']), np.inf)   # time each person's report reached the operator
    for k in range(len(found)):
        hit = np.nonzero((rid >> k) & 1)[0]
        if len(hit): found[k] = t[hit[0]]
    if res['time'] is not None: found[np.isinf(found)] = res['time']   # the last reports arrive at the completion step
    lost = [(e[0], int(e[1].split()[1])) for e in res['events'] if 'lost' in e[1]]
    return dict(t=t, p=z['p'], txy=z['txy'], wall=z['wall'], plan=z['plan_wall'], found=found, res=res, lost=lost)


def frame(ax, d, T, radio=None, trail=True):
    """Draw one moment T of a recorded flight on an axis that already shows the building."""
    k = min(np.searchsorted(d['t'], T), len(d['t']) - 1)
    arts = []
    for i in range(d['p'].shape[1]):
        lt = next((tl for tl, j in d['lost'] if j == i), None)
        kk = k if lt is None or T < lt else min(np.searchsorted(d['t'], lt), k)
        if trail: arts += ax.plot(d['p'][:kk + 1, i, 0], d['p'][:kk + 1, i, 1], color=DRONE[i], lw=1.0, alpha=0.85, zorder=3)
        x, y = d['p'][kk, i, :2]
        if lt is not None and T >= lt:
            arts += ax.plot(x, y, 'x', color=DRONE[i], ms=8, mew=2.0, zorder=6)
        else:
            arts += ax.plot(x, y, 'o', color=DRONE[i], ms=6.5, mec='white', mew=0.8, zorder=6)
    if radio:
        pos = [d['p'][k, i, :2] for i in range(d['p'].shape[1]) if not any(j == i and T >= tl for tl, j in d['lost'])] + [OP]
        for a in range(len(pos)):
            for b in range(a + 1, len(pos)):
                if np.linalg.norm(pos[a] - pos[b]) <= radio:
                    arts += ax.plot([pos[a][0], pos[b][0]], [pos[a][1], pos[b][1]], color=G2, lw=0.7, ls=(0, (2, 2)), zorder=2)
    got = d['found'] <= T
    arts.append(ax.scatter(d['txy'][~got, 0], d['txy'][~got, 1], s=42, facecolor='white', edgecolor=ORANGE, lw=1.6, zorder=5))
    arts.append(ax.scatter(d['txy'][got, 0], d['txy'][got, 1], s=42, facecolor=GREEN, edgecolor='white', lw=0.8, zorder=5))
    arts += ax.plot(*OP, 's', color=INK, ms=6, zorder=6)
    return arts


def legend_handles(radio=False, lost=True, changes=False):
    h = [Line2D([], [], color=G1, marker='o', ms=6, mec='white', label='drone and its path (one colour each)')]
    if lost: h.append(Line2D([], [], color=VERM, marker='x', ls='', ms=7, mew=2, label='lost drone'))
    h += [Line2D([], [], marker='o', ls='', ms=6.5, mfc='white', mec=ORANGE, mew=1.6, label='person, not yet reported'),
          Line2D([], [], marker='o', ls='', ms=6.5, mfc=GREEN, mec='white', label='person, report at operator'),
          Line2D([], [], marker='s', ls='', ms=6, color=INK, label='operator at entrance')]
    if radio: h.append(Line2D([], [], color=G2, lw=0.8, ls=(0, (2, 2)), label='radio link (8 m)'))
    if changes: h += [Patch(color=VERM, label='door shut, open on the plan'), Patch(color=SKY, label='opening not on the plan')]
    return h


# ---------- figure 1: setup (plan vs real building) ----------
def fig_setup():
    d = load(100, 'greedy', 'changed+lost')
    fig, axs = plt.subplots(1, 2, figsize=(9.0, 3.9), constrained_layout=True)
    draw_building(axs[0], d['plan']); axs[0].set_title('Floor plan given to the preprogrammed baseline')
    axs[0].plot(*OP, 's', color=INK, ms=6)
    draw_building(axs[1], d['wall'], plan=d['plan']); axs[1].set_title('Building the drones actually fly in')
    axs[1].scatter(d['txy'][:, 0], d['txy'][:, 1], s=42, facecolor='white', edgecolor=ORANGE, lw=1.6, zorder=5)
    axs[1].plot(*OP, 's', color=INK, ms=6)
    letter(axs[0], 'a'); letter(axs[1], 'b')
    h = [Patch(color='#404040', label='wall'), Patch(color=VERM, label='door shut, open on the plan'),
         Patch(color=SKY, label='opening not on the plan'),
         Line2D([], [], marker='o', ls='', ms=6.5, mfc='white', mec=ORANGE, mew=1.6, label='hidden person (6)'),
         Line2D([], [], marker='s', ls='', ms=6, color=INK, label='operator and take-off point')]
    strip(fig, h, ncol=5, y=0.0)
    fig.savefig(os.path.join(OUT, 'fig_setup.png'), bbox_inches='tight', pad_inches=0.05); plt.close(fig)


# ---------- figure 2: everyone found vs time (short radio, one lost) ----------
ARMS = [('greedy', 'Adaptive team (no floor plan)', BLUE, '-'),
        ('sweep_expect', 'Plan, takes over when lost drone should be in radio range', VERM, '-'),
        ('sweep_sched', 'Plan, backup takes over when lost drone should have finished', ORANGE, '-'),
        ('sweep', 'Plan, takes over after 6 s of silence', G2, '-'),
        ('sweep_none', 'Plan, no takeover', G3, '-')]


def fig_found():
    rs = [r for r in rows('g2b_official.json') + rows('g2c_official.json') if r['scen'] == 'lost+radio']
    ts = np.arange(0, 301, 1.0)
    fig, ax = plt.subplots(figsize=(7.2, 3.6), constrained_layout=True)
    ax.axvline(LIM, color=G3, lw=0.8, zorder=0)
    hs = []
    for arm, lab, c, ls in ARMS:
        tm = np.array([tt(r) for r in rs if r['arm'] == arm]); assert len(tm) == 50, (arm, len(tm))
        y = [(tm <= x).sum() for x in ts]
        ax.step(ts, y, where='post', color=c, lw=2.0 if arm == 'greedy' else 1.4, ls=ls, zorder=3 if arm == 'greedy' else 2)
        n180 = int((tm <= LIM).sum())
        hs.append(Line2D([], [], color=c, lw=2.0 if arm == 'greedy' else 1.4, label=f'{lab}  ({n180} of 50 by 3 min)'))
    ax.set_xlim(0, 300); ax.set_ylim(0, 51); ax.set_xticks(range(0, 301, 60)); ax.set_yticks(range(0, 51, 10))
    ax.set_xlabel('time since take-off (s)'); ax.set_ylabel('buildings with every person reported (of 50)')
    ax.grid(axis='y'); ax.set_title('8 m radio, one drone lost at 40 s, 50 held-out buildings (seeds 150 to 199)')
    fig.legend(handles=hs, loc='upper left', bbox_to_anchor=(0.07, 0.0), ncol=1, frameon=False, fontsize=8.5)
    fig.savefig(os.path.join(OUT, 'fig_found_vs_time.png'), bbox_inches='tight', pad_inches=0.05); plt.close(fig)


# ---------- figure 3: language-model planner vs preprogrammed plan, per building ----------
def fig_llm():
    llm = [r for r in rows('g2_llm.json') if r['arm'] == 'llm'] + [r for r in rows('g3b_partial.jsonl') if r['arm'] == 'llm']
    off = {(r['seed'], r['arm'], r['scen']): r for r in rows('g2_official.json')}
    fig, axs = plt.subplots(1, 2, figsize=(8.0, 3.9), constrained_layout=True, sharey=True)
    for ax, scen, title, L in zip(axs, ('changed', 'changed+lost'), ('Building differs from plan, nobody lost',
                                                                 'Building differs from plan, one drone lost at 40 s'), 'ab'):
        rr = sorted([r for r in llm if r['scen'] == scen], key=lambda r: r['seed']); assert len(rr) == 50
        x = np.array([tt(off[(r['seed'], 'sweep', scen)]) for r in rr]); y = np.array([tt(r) for r in rr])
        lo, hi = 30, 190
        ax.fill_between([lo, hi], [lo, lo], [lo, hi], color=G4, lw=0, zorder=0)
        ax.plot([lo, hi], [lo, hi], color=G2, lw=0.8, zorder=1)
        ax.scatter(x, y, s=18, color=BLUE, edgecolor='white', lw=0.5, zorder=3)
        ax.plot(np.median(x), np.median(y), 'D', color=VERM, ms=7, mec='white', zorder=4)
        ax.set_xlim(lo, hi); ax.set_ylim(lo, hi); ax.set_aspect('equal')
        ax.set_xlabel('preprogrammed plan, time to report everyone (s)'); ax.set_title(title, fontsize=8.5)
        letter(ax, L)
        print(scen, 'medians llm', np.median(y), 'sweep', np.median(x), 'llm faster', int((y < x).sum()))
    axs[0].set_ylabel('language-model planner (s)')
    h = [Line2D([], [], marker='o', ls='', ms=5, color=BLUE, mec='white', label='one building (50 per panel, seeds 100 to 149)'),
         Line2D([], [], marker='D', ls='', ms=6.5, color=VERM, mec='white', label='medians'),
         Patch(color=G4, label='below the line, language model faster')]
    strip(fig, h, ncol=3, y=0.0)
    fig.savefig(os.path.join(OUT, 'fig_llm.png'), bbox_inches='tight', pad_inches=0.05); plt.close(fig)


# ---------- figure 4 / GIF: building 152, three planners side by side ----------
PANELS = [('greedy', 'Adaptive team'), ('sweep_sched', 'Plan, backup after expected finish'),
          ('sweep_expect', 'Plan, takeover by radio range')]
PANELS_LLM = [('sweep', 'Preprogrammed plan'), ('greedy', 'Adaptive team'), ('llm', 'Language-model planner')]


def flight_fig(T_list=None, gif=False, seed=152, scen='lost+radio', panels=PANELS, name='152', t_end=210):
    radio = 8.0 if 'radio' in scen else None; changed = 'changed' in scen
    ds = [load(seed, a, scen) for a, _ in panels]
    fig, axs = plt.subplots(1, 3, figsize=(10.5, 3.75), layout='constrained')
    fig.get_layout_engine().set(h_pad=0.02, w_pad=0.04)
    for ax, d in zip(axs, ds): draw_building(ax, d['wall'], plan=d['plan'] if changed else None)
    for ax in axs[1:]: ax.set_ylabel('')
    fig.legend(handles=legend_handles(radio=radio is not None, changes=changed), loc='outside lower center',
               ncol=3 if not changed else 4, frameon=False, handlelength=1.6, columnspacing=1.4)
    arts = []

    def draw(T):
        for a in arts: a.remove()
        arts.clear()
        for ax, d, (_, lab) in zip(axs, ds, panels):
            arts.extend(frame(ax, d, T, radio=radio))
            n = int((d['found'] <= T).sum()); done = d['res']['time']
            st = f'all 6 reported at {done:.0f} s' if done is not None and T >= done else f'{n} of 6 reported'
            ax.set_title(f'{lab}\nt = {min(T, 240):.0f} s, {st}', fontsize=8.5)
    if gif:
        Ts = list(np.arange(0, t_end + 1, 2.0)) + [float(t_end)] * 15
        a = anim.FuncAnimation(fig, lambda T: draw(T), frames=Ts, blit=False)
        a.save(os.path.join(OUT, f'replay_{name}.gif'), writer=anim.PillowWriter(fps=10), dpi=110)
    else:
        draw(T_list)
        fig.savefig(os.path.join(OUT, f'fig_flight_{name}.png'), bbox_inches='tight', pad_inches=0.05)
    plt.close(fig)


plt.rcParams.update({'font.size': 10, 'axes.titlesize': 10, 'axes.labelsize': 10, 'legend.fontsize': 9.5})

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--gif', action='store_true'); a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    fig_setup(); fig_found(); fig_llm(); flight_fig(121.0)
    flight_fig(83.0, seed=100, scen='changed+lost', panels=PANELS_LLM, name='100')
    if a.gif:
        flight_fig(gif=True)
        flight_fig(gif=True, seed=100, scen='changed+lost', panels=PANELS_LLM, name='100', t_end=150)
