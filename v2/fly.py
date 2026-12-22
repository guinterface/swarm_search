"""Fly N MuJoCo Crazyflies along grid plans through a v1 building. Used by G1 (fixed sweep).

    python3 fly.py --seed 17 --out runs/g1_seed17.npz
"""
import argparse, json, os, time
import numpy as np
import mujoco
import world as W
from world import v1
from control import Controller, PathFollower, simplify

STARTS = [(1, 1), (3, 1), (1, 3), (3, 3)]


def sweep_plans(b, n):
    """v1's fixed sweep: rooms in boustrophedon order, split into contiguous blocks, lawnmower in each."""
    nR = len(b.rooms); rx = 4; order = []
    for j in range(nR // rx):
        row = list(range(j * rx, (j + 1) * rx)); order += row if j % 2 == 0 else row[::-1]
    blocks = [order[k * nR // n:(k + 1) * nR // n] for k in range(n)]
    return [[w for r in blk for w in b.lawnmower(r)] for blk in blocks], blocks


def grid_path(b, start, wps):
    cells = [start]
    for w in wps:
        while cells[-1] != w:
            nxt = b.step_toward(cells[-1], w)
            if nxt == cells[-1]:
                break
            cells.append(nxt)
    return cells


class Swarm:
    def __init__(self, b, starts, moment_ctrl_max=1.0, timestep=0.002):
        self.b = b
        self.n = len(starts)
        xml = W.scene_xml(b, [W.cell_xy(s) for s in starts], moment_ctrl_max, timestep)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.ctl = Controller(self.n, moment_ctrl_max=moment_ctrl_max)
        names = lambda t, i: mujoco.mj_id2name(self.m, t, i) or ''
        G = mujoco.mjtObj.mjOBJ_GEOM
        self.wall_ids = {i for i in range(self.m.ngeom) if names(G, i).startswith('wall')}
        self.col_ids = {mujoco.mj_name2id(self.m, G, f'cf{i}_col'): i for i in range(self.n)}
        self.qadr = [self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, f'cf{i}')] for i in range(self.n)]
        self.vadr = [self.m.jnt_dofadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, f'cf{i}')] for i in range(self.n)]

    def state(self):
        q, v = self.d.qpos, self.d.qvel
        p = np.stack([q[a:a + 3] for a in self.qadr]); quat = np.stack([q[a + 3:a + 7] for a in self.qadr])
        lin = np.stack([v[a:a + 3] for a in self.vadr]); ang = np.stack([v[a + 3:a + 6] for a in self.vadr])
        return p, lin, quat, ang   # freejoint: linear vel world frame, angular vel body frame

    def contacts(self):
        """(drone, other) pairs in contact now: other = 'wall', 'floor', or ('drone', j)."""
        out = []
        if self.d.ncon == 0:
            return out
        g = self.d.contact.geom[:self.d.ncon]
        for g1, g2 in g:
            for a, o in ((g1, g2), (g2, g1)):
                if a in self.col_ids:
                    i = self.col_ids[a]
                    if o in self.wall_ids: out.append((i, 'wall'))
                    elif o in self.col_ids: out.append((i, ('drone', self.col_ids[o])))
                    else: out.append((i, 'floor'))
        return out


def fly(seed, out=None, moment_ctrl_max=100.0, t_launch=3.0, stagger=6.0, t_max=600.0, log_dt=0.02, v_max=1.0, substeps=2, yield_r=0.7):
    b = v1.Building(seed)
    n = len(STARTS)
    plans, blocks = sweep_plans(b, n)
    paths = [simplify(grid_path(b, s, p)) for s, p in zip(STARTS, plans)]
    fol = [PathFollower([W.cell_xy(c) for c in pth], v_max=v_max) for pth in paths]
    sw = Swarm(b, STARTS, moment_ctrl_max)
    m, d = sw.m, sw.d
    dt = m.opt.timestep * substeps
    home = np.array([W.cell_xy(s) for s in STARTS])
    log = dict(t=[], p=[], q=[], ref=[]); wall_hits, drone_hits = [], []
    floor_after_takeoff = []
    t0 = time.perf_counter(); steps = 0
    end_t = None
    while d.time < t_max:
        t = d.time
        p, v, q, w = sw.state()
        p_ref = np.zeros((n, 3)); v_ref = np.zeros((n, 3))
        for i in range(n):
            if t < t_launch + stagger * (n - 1 - i):   # drone n-1 leaves first, drone 0 (start room) last
                p_ref[i, :2] = home[i]
            else:
                # yield: wait while an earlier-launched (higher-index) drone is close and in front
                r0, vr0 = fol[i].ref(); hold = False
                dirn = vr0 / (np.linalg.norm(vr0) + 1e-9) if np.linalg.norm(vr0) > 1e-6 else (r0 - p[i, :2])
                for j in range(i + 1, n):
                    rel = p[j, :2] - p[i, :2]
                    if np.linalg.norm(rel) < yield_r and rel @ dirn > 0:
                        hold = True
                if hold:
                    fol[i].speed = 0.0
                else:
                    fol[i].step(dt, p[i, :2])
                r, vr = fol[i].ref(); p_ref[i, :2] = r; v_ref[i, :2] = vr
            z = W.FLY_Z * min(1.0, t / 2.0)
            p_ref[i, 2] = max(z, 0.03); v_ref[i, 2] = W.FLY_Z / 2.0 if t < 2.0 else 0.0
        d.ctrl[:] = sw.ctl(p, v, q, w, p_ref, v_ref, np.zeros(n)).ravel()
        mujoco.mj_step(m, d, nstep=substeps); steps += 1
        for i, o in sw.contacts():
            if o == 'wall': wall_hits.append((round(d.time, 3), i))
            elif isinstance(o, tuple): drone_hits.append((round(d.time, 3), i, o[1]))
            elif d.time > 3.0: floor_after_takeoff.append((round(d.time, 3), i))
        if steps % max(1, int(round(log_dt / dt))) == 0:
            log['t'].append(d.time); log['p'].append(p.copy()); log['q'].append(q.copy()); log['ref'].append(p_ref.copy())
        if end_t is None and all(f.done() for f in fol):
            end_t = d.time
        if end_t is not None and d.time > end_t + 1.0:
            break
    wall_s = time.perf_counter() - t0
    P = np.array(log['p']); T = np.array(log['t']); R = np.array(log['ref'])
    after = T > 3.0
    zerr = np.abs(P[after, :, 2] - W.FLY_Z)
    track = np.linalg.norm(P[:, :, :2] - R[:, :, :2], axis=2)
    dd = np.linalg.norm(P[:, :, None, :] - P[:, None, :, :], axis=3) + np.eye(n) * 99
    res = dict(seed=seed, sim_time=round(float(d.time), 2), wall_time=round(wall_s, 2),
               realtime_factor=round(float(d.time) / wall_s, 1), steps=steps,
               all_plans_done=end_t is not None, plans_done_at=end_t,
               wall_contacts=len(wall_hits), first_wall_contacts=wall_hits[:5],
               drone_contacts=len(drone_hits), floor_contacts_after_3s=len(floor_after_takeoff),
               max_alt_err=round(float(zerr.max()), 3), max_xy_track_err=round(float(track.max()), 3),
               min_drone_dist=round(float(dd.min()), 3), blocks=blocks, moment_ctrl_max=moment_ctrl_max,
               path_lengths_m=[round(float(np.sum(np.linalg.norm(np.diff(f.pts, axis=0), axis=1))), 1) for f in fol])
    if out:
        os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
        np.savez_compressed(out, t=T, p=P, q=np.array(log['q']), ref=R, wall=b.wall, res=json.dumps(res))
    return res


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=17); ap.add_argument('--out', default=None)
    ap.add_argument('--mmax', type=float, default=100.0); ap.add_argument('--tmax', type=float, default=600.0)
    ap.add_argument('--vmax', type=float, default=1.0)
    a = ap.parse_args()
    print(json.dumps(fly(a.seed, a.out, a.mmax, t_max=a.tmax, v_max=a.vmax), indent=1))
