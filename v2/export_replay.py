"""Export logged runs (same building, several arms) to one JSON for the three.js replay page.

    python3 export_replay.py runs/rec/104_sweep_changed.npz runs/rec/104_greedy_changed.npz --out replay/data.json
"""
import argparse, json, os
import numpy as np


def yaw_of(q):
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('npz', nargs='+'); ap.add_argument('--out', default='replay/data.json')
    ap.add_argument('--every', type=int, default=2, help='keep every k-th logged frame (log is 10 Hz)')
    ap.add_argument('--title', default='Drone search replay'); ap.add_argument('--caption', default='')
    ap.add_argument('--nav', default='', help='link to the other replay page as href|text')
    a = ap.parse_args()
    runs = []; base = None
    for f in a.npz:
        z = np.load(f); res = json.loads(str(z['res']))
        k = a.every
        P = z['p'][::k]; Y = yaw_of(z['q'][::k])
        runs.append(dict(arm=res['arm'], scen=res['scen'], seed=res['seed'], complete_s=res['time'],
                         t=np.round(z['t'][::k], 2).tolist(),
                         pos=np.round(P, 3).tolist(), yaw=np.round(Y, 3).tolist(), reported=z['rep'][::k].tolist(),
                         found=z['rid'][::k].tolist() if 'rid' in z else None,
                         events=res.get('events', [])))
        if base is None:
            base = dict(cell=0.5, wall_height=2.0, walls=z['wall'].astype(int).tolist(),
                        plan_walls=z['plan_wall'].astype(int).tolist() if 'plan_wall' in z else None,
                        targets=np.round(z['txy'], 3).tolist(), changes=res.get('changes', []),
                        radio=8.0 if 'radio' in res['scen'] else None)
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    nav = dict(zip(('href', 'text'), a.nav.split('|', 1))) if a.nav else None
    json.dump(dict(building=base, runs=runs, title=a.title, caption=a.caption, nav=nav), open(a.out, 'w'), separators=(',', ':'))
    print('wrote', a.out, os.path.getsize(a.out) // 1024, 'KB')


if __name__ == '__main__':
    main()
