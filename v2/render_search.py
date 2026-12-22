"""Top view of a logged search run: true walls, walls the team mapped, cleared cells, paths, targets.

    python3 render_search.py runs/x.npz [--frame-time 60]   (MUJOCO_GL=egl for --frame-time)
"""
import argparse, json, os
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import world as W

COL = ['tab:red', 'tab:blue', 'tab:green', 'tab:purple']


def top(npz, out=None):
    z = np.load(npz); res = json.loads(str(z['res']))
    wall, kw, miss, P, T = z['wall'], z['known_wall'], z['miss'], z['p'], z['t']
    H, Wd = wall.shape
    img = np.ones((H, Wd, 3))
    img[(~wall) & (miss >= 0.05)] = [0.80, 0.80, 0.80]       # not cleared
    img[wall] = [0.55, 0.55, 0.55]                           # true wall, not mapped
    img[wall & kw] = [0.10, 0.10, 0.10]                      # mapped wall
    img[kw & ~wall] = [1.0, 0.0, 1.0]                        # mapped wall that is not a wall (error)
    fig, ax = plt.subplots(figsize=(9, 7))
    ax.imshow(img, origin='lower', extent=(0, Wd * W.CELL, 0, H * W.CELL), interpolation='nearest')
    for i in range(P.shape[1]):
        ax.plot(P[:, i, 0], P[:, i, 1], color=COL[i], lw=1.0, label=f'drone {i}')
        ax.plot(*P[-1, i, :2], 'o', color=COL[i], mec='k')
    ax.plot(z['txy'][:, 0], z['txy'][:, 1], '*', ms=14, color='gold', mec='k')
    ax.legend(fontsize=7, loc='upper right')
    ax.set_title(f"seed {res['seed']} {res['arm']} {res['scen']}: complete at {res['time']} s, reported {res['reported']}/6, "
                 f"wall contacts {res['wall_contacts']}", fontsize=9)
    out = out or os.path.splitext(npz)[0] + '_top.png'
    fig.savefig(out, dpi=100, bbox_inches='tight'); plt.close(fig)
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('npz'); a = ap.parse_args()
    print(top(a.npz))
