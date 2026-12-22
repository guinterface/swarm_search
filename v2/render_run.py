"""Render a logged run: MuJoCo frames (EGL) at chosen times plus a top view of the flown paths.

    MUJOCO_GL=egl python3 render_run.py runs/g1_seed17.npz --times 20 45 80
"""
import argparse, json, os
import numpy as np
import mujoco
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import world as W
from world import v1
from fly import STARTS


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('npz'); ap.add_argument('--times', type=float, nargs='+', default=[30.0])
    a = ap.parse_args()
    z = np.load(a.npz); res = json.loads(str(z['res']))
    b = v1.Building(res['seed'])
    T, P, Q = z['t'], z['p'], z['q']
    stem = os.path.splitext(a.npz)[0]
    # top view
    fig, ax = plt.subplots(figsize=(9, 7))
    ax.imshow(b.wall, cmap='Greys', origin='lower', extent=(0, b.W * W.CELL, 0, b.H * W.CELL))
    cols = ['tab:red', 'tab:blue', 'tab:green', 'tab:orange']
    for i in range(P.shape[1]):
        ax.plot(P[:, i, 0], P[:, i, 1], color=cols[i], lw=1.2, label=f'drone {i}')
        ax.plot(*P[0, i, :2], 'o', color=cols[i])
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f"seed {res['seed']}: flown paths (MuJoCo), wall contacts {res['wall_contacts']}, max altitude error {res['max_alt_err']} m")
    fig.savefig(stem + '_top.png', dpi=110, bbox_inches='tight'); plt.close(fig)
    # altitude trace
    fig, ax = plt.subplots(figsize=(9, 3))
    for i in range(P.shape[1]):
        ax.plot(T, P[:, i, 2], color=cols[i], lw=1)
    ax.axhspan(W.FLY_Z - 0.2, W.FLY_Z + 0.2, color='0.9'); ax.axvline(3.0, color='0.5', ls=':')
    ax.set_xlabel('time (s)'); ax.set_ylabel('z (m)'); ax.set_title('altitude, band = 1.0 +/- 0.2 m, bar applies after 3 s')
    fig.savefig(stem + '_alt.png', dpi=110, bbox_inches='tight'); plt.close(fig)
    # MuJoCo frames
    m = mujoco.MjModel.from_xml_string(W.scene_xml(b, [W.cell_xy(s) for s in STARTS], 100.0))
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, 720, 1280)
    cam = mujoco.MjvCamera(); cam.lookat[:] = [b.W * W.CELL / 2, b.H * W.CELL / 2, 0]
    cam.distance, cam.elevation, cam.azimuth = 26.0, -55.0, 90.0
    for t in a.times:
        k = int(np.argmin(np.abs(T - t)))
        for i in range(P.shape[1]):
            adr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f'cf{i}')]
            d.qpos[adr:adr + 3] = P[k, i]; d.qpos[adr + 3:adr + 7] = Q[k, i]
        mujoco.mj_forward(m, d)
        r.update_scene(d, cam); plt.imsave(f'{stem}_t{int(t)}_wide.png', r.render())
        # close chase view of drone 0
        c2 = mujoco.MjvCamera(); c2.lookat[:] = P[k, 0]; c2.distance, c2.elevation, c2.azimuth = 1.2, -20.0, 200.0
        r.update_scene(d, c2); plt.imsave(f'{stem}_t{int(t)}_close.png', r.render())
        # onboard camera of drone 1
        r.update_scene(d, camera='cam1'); plt.imsave(f'{stem}_t{int(t)}_cam1.png', r.render())
    print('wrote', stem + '_*.png')


if __name__ == '__main__':
    main()
