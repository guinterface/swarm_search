"""G2: search of an unknown building by 4 MuJoCo Crazyflies (PREREG.md, G2 entry).

Each drone builds its own map from ray-cast sensing (forward camera + 4 range rays), shares it over a
range-limited multi-hop radio, detects lost teammates by heartbeat, and reports target positions to the
operator at the entrance. Arms: 'sweep' (preprogrammed strips with takeover), 'greedy' (frontier regions),
'llm' (frontier regions chosen by a language model, see planner_llm.py).

    python3 search3d.py --seed 3 --arm greedy --scen lost --out runs/dev.npz
"""
import argparse, json, math, os, random, time
from collections import deque
import numpy as np
import mujoco
import world as W
from world import v1
from control import Controller, PathFollower, simplify

STARTS = [(1, 1), (3, 1), (1, 3), (3, 3)]
ALT = [0.7, 0.9, 1.1, 1.3]          # one altitude layer per drone (deconfliction)
CAM_RANGE, CAM_HFOV = 6.0, math.radians(90)
RANGER_RANGE = 4.0
SENSE_DT, PLAN_DT, COMM_DT = 0.2, 0.5, 1.0
T_UNKNOWN, T_RELEASE = 2.0, 6.0
CLEAR = 0.05                        # a cell is cleared when its miss probability is below this
REGION = 6                          # frontier regions are 6 x 6 cells (3 m), not aligned to rooms
CLAIM_PENALTY = 10.0                # metres added to a region another drone claims
SPREAD = 8.0                        # the penalty falls to 0 this far (m) from a claimed region
T_LOSE = 40.0
T_END = 600.0
SCHED_SLACK, SCHED_MARGIN = 1.3, 15.0
EXPECT_MARGIN = 4.0          # G2c sweep_expect: plan-predicted position must be this far inside radio range
LANE = 6                            # sweep line spacing, cells (3 m)


def p_detect(L):
    return np.clip(0.5 * (1.0 - L / CAM_RANGE), 0.0, None)


class Knowledge:
    """What one drone (or the operator) knows. Merged over the radio."""

    def __init__(self, H, W_, n):
        self.wall = np.zeros((H, W_), bool)
        self.miss = np.ones((H, W_))
        self.reports = {}                  # target id -> {source drone: [estimates]}
        self.heard = np.zeros(n)           # last time each drone was heard
        self.claims = {}                   # drone -> (region, time)
        self.plans = {}                    # drone -> (waypoint list, time)
        self.takeovers = {}                # lost drone -> (taker, time)

    def merge_from(self, others):
        for o in others:
            self.wall |= o.wall
            np.minimum(self.miss, o.miss, out=self.miss)
            for tid, srcs in o.reports.items():
                mine = self.reports.setdefault(tid, {})
                for s, est in srcs.items():
                    if len(est) > len(mine.get(s, [])): mine[s] = list(est)
            np.maximum(self.heard, o.heard, out=self.heard)
            for dct, odct in ((self.claims, o.claims), (self.plans, o.plans), (self.takeovers, o.takeovers)):
                for k, v in odct.items():
                    if k not in dct or v[1] > dct[k][1]: dct[k] = v


def bfs(passable, start):
    H, W_ = passable.shape
    dist = np.full((H, W_), -1, int); par = {}
    sx, sy = start
    if not passable[sy, sx]:
        passable = passable.copy(); passable[sy, sx] = True
    dist[sy, sx] = 0; q = deque([start])
    while q:
        x, y = q.popleft(); dd = dist[y, x] + 1
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < W_ and 0 <= ny < H and dist[ny, nx] < 0 and passable[ny, nx]:
                dist[ny, nx] = dd; par[(nx, ny)] = (x, y); q.append((nx, ny))
    return dist, par


def backtrack(par, start, goal):
    path = [goal]
    while path[-1] != start:
        path.append(par[path[-1]])
    return path[::-1]


class Run:
    def __init__(self, seed, arm, scen, n=4, n_targets=6, record=False, llm=None):
        self.seed, self.arm, self.scen, self.n = seed, arm, scen, n
        # sweep takeover variants (PREREG G2b): 'sweep' = take over after 6 s silence, 'sweep_none' = never,
        # 'sweep_sched' = take over only once the silent drone should have finished its plan (+ SCHED_MARGIN)
        self.arm_label = arm; self.tk_rule = '6s'
        if arm in ('sweep_none', 'sweep_sched', 'sweep_expect'):
            self.tk_rule = arm[6:]; self.arm = arm = 'sweep'
        if arm == 'llm_claude':                           # PREREG Amendment 7: same llm arm, Claude as the model
            self.arm = arm = 'llm'
        self.b = b = v1.Building(seed)
        self.plan_wall = b.wall.copy()                    # the floor plan
        self.changes = []
        if 'changed' in scen:
            self.change_doors(b, random.Random(seed + 2000))
        self.H, self.W = b.H, b.W
        rng = random.Random(seed + 1000)
        interior = [(x, y) for (x, y) in b.free if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in b.rooms)]
        interior = [c for c in interior if c[0] > 4 or c[1] > 4]          # not on the launch pad
        self.tcells = rng.sample(interior, n_targets)
        self.txy = np.array([W.cell_xy(c) for c in self.tcells])
        self.rng = np.random.default_rng(seed + 7)
        self.R = 8.0 if 'radio' in scen else 1e9
        self.lose = (1, T_LOSE) if 'lost' in scen else None
        xml = W.scene_xml(b, [W.cell_xy(s) for s in STARTS[:n]], 100.0, targets=self.txy)
        self.m = mujoco.MjModel.from_xml_string(xml); self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        G = mujoco.mjtObj.mjOBJ_GEOM
        self.wall_geoms = np.array([(mujoco.mj_id2name(self.m, G, i) or '').startswith('wall') for i in range(self.m.ngeom)])
        self.col_ids = {mujoco.mj_name2id(self.m, G, f'cf{i}_col'): i for i in range(n)}
        J = mujoco.mjtObj.mjOBJ_JOINT
        self.qadr = [self.m.jnt_qposadr[mujoco.mj_name2id(self.m, J, f'cf{i}')] for i in range(n)]
        self.vadr = [self.m.jnt_dofadr[mujoco.mj_name2id(self.m, J, f'cf{i}')] for i in range(n)]
        self.ctl = Controller(n, moment_ctrl_max=100.0)
        self.know = [Knowledge(self.H, self.W, n) for _ in range(n + 1)]   # index n = operator
        self.alive = [True] * n
        self.home = [W.cell_xy(s) for s in STARTS[:n]]
        self.fol = [None] * n; self.goal = [None] * n; self.pcells = [None] * n
        self.yaw_ref = np.zeros(n)
        self.ggroup = np.array([1, 0, 0, 0, 0, 0], np.uint8)
        offs = []
        r = int(CAM_RANGE / W.CELL) + 1
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if (dx * dx + dy * dy) * W.CELL ** 2 <= CAM_RANGE ** 2: offs.append((dx, dy))
        self.offs = np.array(offs)
        self.record = record; self.log = dict(t=[], p=[], q=[], rep=[], rid=[]); self.events = []
        self.wall_contacts = 0; self.touch_steps = 0; self.touch_prev = set()
        self.llm = llm; self.llm_calls = 0; self.llm_fallbacks = 0
        if arm == 'sweep':
            self.init_sweep()
        self.mode = ['search'] * n

    # ---------------- sensing ----------------
    def state(self):
        q, v = self.d.qpos, self.d.qvel
        p = np.stack([q[a:a + 3] for a in self.qadr]); quat = np.stack([q[a + 3:a + 7] for a in self.qadr])
        lin = np.stack([v[a:a + 3] for a in self.vadr]); ang = np.stack([v[a + 3:a + 6] for a in self.vadr])
        return p, lin, quat, ang

    def sense(self, i, p, quat):
        K = self.know[i]
        w, x, y, z = quat
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        cx, cy = int(p[0] / W.CELL), int(p[1] / W.CELL)
        cells = self.offs + np.array([cx, cy])
        ok = (cells[:, 0] >= 0) & (cells[:, 0] < self.W) & (cells[:, 1] >= 0) & (cells[:, 1] < self.H)
        cells = cells[ok]
        pts = np.column_stack([(cells + 0.5) * W.CELL, np.full(len(cells), 0.05)])
        vec = pts - p
        hor = np.arctan2(vec[:, 1], vec[:, 0]) - yaw
        hor = (hor + np.pi) % (2 * np.pi) - np.pi
        hd = np.hypot(vec[:, 0], vec[:, 1])
        inview = (np.abs(hor) <= CAM_HFOV / 2) | (hd <= 0.6)
        cells, vec = cells[inview], vec[inview]
        L = np.linalg.norm(vec, axis=1)
        unit = vec / L[:, None]
        nr = len(unit)
        gid = np.zeros(nr, np.int32); dist = np.zeros(nr); nrm = np.zeros(3 * nr)
        mujoco.mj_multiRay(self.m, self.d, p, unit.ravel(), self.ggroup, 1, -1, gid, dist, nrm, nr, CAM_RANGE + 1)
        nrm = nrm.reshape(-1, 3)
        vis = (dist < 0) | (dist >= L - 0.02)
        vc = cells[vis]; vL = L[vis]
        K.miss[vc[:, 1], vc[:, 0]] *= 1.0 - p_detect(vL)
        hit = ~vis & (gid >= 0) & (dist > 0.08)        # ignore hits from a body touching a wall
        if hit.any():
            hp = p + unit[hit] * dist[hit][:, None] - 0.05 * nrm[hit]   # step into the wall along its surface normal
            hp = self.into_box(hp, gid[hit])
            hc = (hp[:, :2] / W.CELL).astype(int)
            wl = self.wall_geoms[gid[hit]]
            K.wall[hc[wl, 1], hc[wl, 0]] = True
        # targets
        vset = {(int(a), int(b_)): l for (a, b_), l in zip(vc, vL)}
        for k, c in enumerate(self.tcells):
            if c in vset and self.rng.random() < p_detect(vset[c]):
                est = self.txy[k] + self.rng.normal(0, 0.05 * vset[c], 2)
                K.reports.setdefault(k, {}).setdefault(i, []).append(est)
        # range rays (front, left, back, right)
        dirs = np.array([[math.cos(yaw + a), math.sin(yaw + a), 0.0] for a in (0, math.pi / 2, math.pi, -math.pi / 2)])
        gid4 = np.zeros(4, np.int32); d4 = np.zeros(4); n4 = np.zeros(12)
        mujoco.mj_multiRay(self.m, self.d, p, dirs.ravel(), self.ggroup, 1, -1, gid4, d4, n4, 4, RANGER_RANGE)
        n4 = n4.reshape(4, 3)
        for k in range(4):
            if 0.08 < d4[k] <= RANGER_RANGE and gid4[k] >= 0 and self.wall_geoms[gid4[k]]:
                hp = self.into_box((p + dirs[k] * d4[k] - 0.05 * n4[k])[None], gid4[k:k + 1])[0]
                K.wall[int(hp[1] / W.CELL), int(hp[0] / W.CELL)] = True
        return yaw

    def into_box(self, pts, gids):
        """Clamp points to just inside the (axis-aligned) wall box that was hit, so edge hits never land in a door cell."""
        c = self.m.geom_pos[gids][:, :2]; h = self.m.geom_size[gids][:, :2] - 0.01
        out = pts.copy(); out[:, :2] = np.clip(pts[:, :2], c - h, c + h)
        return out

    # ---------------- radio ----------------
    def comms(self, t, p):
        nodes = [i for i in range(self.n) if self.alive[i]] + [self.n]
        pos = {i: p[i, :2] for i in nodes if i < self.n}; pos[self.n] = np.array(self.home[0])
        seen = set()
        for s in nodes:
            if s in seen: continue
            comp, q = [s], [s]; seen.add(s)
            while q:
                a = q.pop()
                for c in nodes:
                    if c not in seen and np.linalg.norm(pos[a] - pos[c]) <= self.R:
                        seen.add(c); comp.append(c); q.append(c)
            for i in comp:
                if i < self.n: self.know[i].heard[i] = t
            ref = self.know[comp[0]]
            ref.merge_from([self.know[i] for i in comp[1:]])
            for i in comp:
                if i < self.n: ref.heard[i] = t
            for i in comp[1:]:
                k = self.know[i]
                k.wall[:] = ref.wall; k.miss[:] = ref.miss
                k.reports = {tid: {s_: list(e) for s_, e in srcs.items()} for tid, srcs in ref.reports.items()}
                k.heard[:] = ref.heard; k.claims = dict(ref.claims); k.plans = dict(ref.plans); k.takeovers = dict(ref.takeovers)
            # back in range after a takeover: drop duplicated work
            for i in comp:
                if i < self.n and i in ref.takeovers and ref.takeovers[i][1] < t - COMM_DT:
                    taker = ref.takeovers[i][0]
                    if taker is not None and taker not in comp:
                        continue                      # reconcile when the taker is in range too
                    if self.arm == 'sweep' and taker is not None:
                        mine = set(self.wps[i])       # the owner keeps its waypoints, the taker drops them
                        self.wps[taker] = [w for w in self.wps[taker] if w not in mine]
                    for k_ in comp:
                        if k_ < self.n: self.know[k_].takeovers.pop(i, None)
                    self.events.append((round(t, 1), f'drone {i} back in range of drone {taker}, duplicate work dropped'))

    # ---------------- planning ----------------
    @staticmethod
    def doors_of(wall):
        H, W_ = wall.shape
        cells = {(x, y) for y in range(H) for x in range(W_) if not wall[y, x] and (x % 11 == 0 or y % 11 == 0)}
        doors = []
        while cells:
            st_ = [cells.pop()]; grp = []
            while st_:
                c = st_.pop(); grp.append(c)
                for nb in ((c[0] + 1, c[1]), (c[0] - 1, c[1]), (c[0], c[1] + 1), (c[0], c[1] - 1)):
                    if nb in cells: cells.remove(nb); st_.append(nb)
            doors.append(sorted(grp))
        return sorted(doors)

    def change_doors(self, b, rng, n_close=2):
        """Close n_close plan doors (keeping every room reachable) and open one door the plan does not have."""
        def connected(wall):
            free = ~wall; dist, _ = bfs(free, (1, 1))
            return all(dist[(r[1] + r[3]) // 2, (r[0] + r[2]) // 2] >= 0 for r in b.rooms)
        # new door between two adjacent rooms with no door in their shared wall
        cand = []
        for j in range(3):
            for i in range(4):
                if i + 1 < 4: cand.append(('v', i, j))
                if j + 1 < 3: cand.append(('h', i, j))
        rng.shuffle(cand)
        for kind, i, j in cand:
            if kind == 'v':
                x = (i + 1) * 11; ys = range(1 + j * 11, 1 + j * 11 + 10)
                if any(not self.plan_wall[y, x] for y in ys): continue
                y0 = 1 + j * 11 + rng.randrange(9); cells = [(x, y0), (x, y0 + 1)]
            else:
                y = (j + 1) * 11; xs = range(1 + i * 11, 1 + i * 11 + 10)
                if any(not self.plan_wall[y, x] for x in xs): continue
                x0 = 1 + i * 11 + rng.randrange(9); cells = [(x0, y), (x0 + 1, y)]
            for (x, y) in cells: b.wall[y, x] = False
            self.changes.append(('opened', cells)); break
        doors = self.doors_of(self.plan_wall); rng.shuffle(doors); closed = 0   # only doors on the plan
        for dr in doors:
            if closed == n_close: break
            w = b.wall.copy()
            for (x, y) in dr: w[y, x] = True
            if connected(w):
                b.wall[:] = w; closed += 1; self.changes.append(('closed', dr))

    def init_sweep(self):
        """Preprogrammed from the floor plan: v1 room blocks, lawnmower in each room."""
        from fly import sweep_plans
        self.wps = [list(p) for p in sweep_plans(self.b, self.n)[0]]

    def init_sweep_rect(self):
        """Preprogrammed: only the outer rectangle is known. 4 vertical strips, lawnmower at LANE spacing."""
        self.wps = []
        for k in range(self.n):
            x0 = 1 + k * (self.W - 2) // self.n; x1 = 1 + (k + 1) * (self.W - 2) // self.n - 1
            pts, row = [], 0
            for y in range(1 + LANE // 2, self.H - 1, LANE):
                xs = list(range(x0, x1 + 1, 4)) + ([x1] if (x1 - x0) % 4 else [])
                pts += [(x, y) for x in (xs if row % 2 == 0 else xs[::-1])]; row += 1
            self.wps.append(pts)

    def work_mask(self, K):
        return (~K.wall) & (K.miss >= CLEAR)

    def region_cost_table(self, i, K, dist, work):
        reach = work & (dist >= 0)
        if not reach.any(): return {}
        ys, xs = np.nonzero(reach)
        regs = {}
        for x, y in zip(xs, ys):
            r = (y // REGION, x // REGION); d = dist[y, x]
            if r not in regs or d < regs[r][0]: regs[r] = (d, (x, y), 0)
        for r in list(regs):
            regs[r] = (regs[r][0], regs[r][1], int(np.sum(reach[r[0] * REGION:(r[0] + 1) * REGION, r[1] * REGION:(r[1] + 1) * REGION])))
        return regs

    def released(self, K, j, t):
        return t - K.heard[j] >= T_RELEASE

    def plan(self, i, t, p):
        K = self.know[i]
        c = (int(p[i, 0] / W.CELL), int(p[i, 1] / W.CELL))
        if self.arm == 'sweep':     # floor plan, corrected by what the sensors saw
            dist, par = bfs(~(K.wall | (self.plan_wall & (K.miss >= 1.0))), c)
        else:
            dist, par = bfs(~K.wall, c)
        goal = None
        if self.arm == 'sweep':
            # takeover of silent teammates' waypoints by the nearest connected drone
            for j in range(self.n):
                if j == i or not self.released(K, j, t) or j in K.takeovers: continue
                if self.tk_rule == 'none': continue
                rem = [w for w in K.plans.get(j, ([], 0))[0] if not self.wp_done(K, w)]
                if self.tk_rule == 'sched' and rem:
                    tp = K.plans[j][1]; pts = [np.array(W.cell_xy(w)) for w in rem]
                    L = sum(np.linalg.norm(a - b) for a, b in zip(pts[:-1], pts[1:]))
                    if t < tp + SCHED_SLACK * L / 1.0 + SCHED_MARGIN: continue
                if self.tk_rule == 'expect' and rem:
                    # G2c baseline: the plan says where drone j should be now. If that point is within radio range of
                    # this drone or of a teammate it hears, silence means j is lost: take over at once (after the 6 s
                    # release). Otherwise j may only be out of range, and nothing is taken over.
                    tp = K.plans[j][1]; pts = [np.array(W.cell_xy(w)) for w in rem]
                    togo = max(0.0, t - tp) * 1.0 / SCHED_SLACK; e = pts[-1]      # expected position along j's path
                    for a, b in zip([pts[0]] + pts[:-1], pts):
                        seg = np.linalg.norm(b - a)
                        if togo <= seg: e = a + (b - a) * (togo / seg) if seg > 1e-9 else b; break
                        togo -= seg
                    heard = [k for k in range(self.n) if k == i or (self.alive[k] and t - K.heard[k] < T_UNKNOWN)]
                    near = any(np.linalg.norm(p[k, :2] - e) <= self.R - EXPECT_MARGIN for k in heard)
                    if not near: continue
                if self.tk_rule in ('sched', 'expect'):
                    # fixed buddy order set before take-off: the first drone after j (j+1, j+2, ...) that this drone
                    # believes is flying takes over; no radio needed, so split groups rarely both take the same work
                    live = lambda k: k == i or (self.alive[k] and t - K.heard[k] < T_UNKNOWN)
                    buddy = next(((j + s) % self.n for s in range(1, self.n) if live((j + s) % self.n)), None)
                    if buddy != i: continue
                    rem = rem if rem else []
                    if not rem: K.takeovers[j] = (None, t); continue
                    self.wps[i] = rem + self.wps[i]; K.takeovers[j] = (i, t)
                    self.events.append((round(t, 1), f'drone {i} takes over {len(rem)} waypoints of drone {j}'))
                    continue
                if not rem: K.takeovers[j] = (None, t); continue
                comp = [k for k in range(self.n) if self.alive[k] and t - K.heard[k] < T_UNKNOWN]
                tgt = np.array(W.cell_xy(rem[0]))
                kbest = min(comp, key=lambda k: np.linalg.norm(p[k, :2] - tgt))
                if kbest == i:
                    self.wps[i] = rem + self.wps[i]; K.takeovers[j] = (i, t)
                    self.events.append((round(t, 1), f'drone {i} takes over {len(rem)} waypoints of drone {j}'))
            reached = lambda w: np.linalg.norm(p[i, :2] - W.cell_xy(w)) < 0.3
            while self.wps[i] and (self.wp_done(K, self.wps[i][0]) or reached(self.wps[i][0])):
                self.wps[i].pop(0)
            K.plans[i] = (list(self.wps[i]), t)
            # unreachable waypoints are kept and retried as the map improves (a door may be found later)
            goal = next((w for w in self.wps[i] if dist[w[1], w[0]] >= 0 and not self.wp_done(K, w)), None)
        else:
            work = self.work_mask(K)
            regs = self.region_cost_table(i, K, dist, work)
            mine = K.claims.get(i, (None, 0))[0]
            others = {K.claims[j][0]: j for j in K.claims if j != i and not self.released(K, j, t) and K.claims[j][0] is not None}
            if mine in others and others[mine] < i: mine = None       # duplicate claim: higher index gives way
            if mine not in regs: mine = None
            if mine is None and regs:
                cost = {r: v[0] * W.CELL + self.claim_penalty(r, others) for r, v in regs.items()}
                if self.arm == 'llm' and self.llm is not None:
                    mine = self.llm(i, t, regs, cost, others, c, self)
                else:
                    mine = min(cost, key=cost.get)
                K.claims[i] = (mine, t)
            if mine is not None:
                goal = regs[mine][1]
            else:
                K.claims[i] = (None, t)
        if goal is None:
            self.mode[i] = 'home'
            goal = STARTS[i]
        else:
            self.mode[i] = 'search'
        blocked = self.pcells[i] is not None and any(K.wall[y, x] for (x, y) in self.pcells[i])
        if goal != self.goal[i] or self.fol[i] is None or self.fol[i].done() or blocked:
            if dist[goal[1], goal[0]] < 0:
                return
            cells = backtrack(par, c, goal) if goal != c else [c]
            pts = [p[i, :2]] + [W.cell_xy(q) for q in simplify(cells)]   # first leg stays inside the drone's own cell
            old = self.fol[i]
            self.fol[i] = PathFollower(pts, v_max=1.0)
            if old is not None: self.fol[i].speed = min(old.speed, 0.25)
            self.goal[i] = goal; self.pcells[i] = cells

    @staticmethod
    def region_centre(r):
        return np.array([(r[1] + 0.5) * REGION * W.CELL, (r[0] + 0.5) * REGION * W.CELL])

    def claim_penalty(self, r, others):
        """CLAIM_PENALTY at a region another drone claims, falling linearly to 0 at SPREAD metres away."""
        c = self.region_centre(r)
        return sum(CLAIM_PENALTY * max(0.0, 1.0 - np.linalg.norm(c - self.region_centre(o)) / SPREAD) for o in others)

    def wp_done(self, K, w):
        x, y = w
        if K.wall[y, x]: return True
        y0, y1, x0, x1 = max(0, y - 4), min(self.H, y + 5), max(0, x - 4), min(self.W, x + 5)
        return not ((~K.wall[y0:y1, x0:x1]) & (K.miss[y0:y1, x0:x1] >= CLEAR)).any()

    # ---------------- main loop ----------------
    def run(self):
        m, d, n = self.m, self.d, self.n
        substeps = 2; dt = m.opt.timestep * substeps
        t0 = time.perf_counter(); k = 0
        next_sense = next_plan = next_comm = 0.0
        done_t = None
        idle_since = None
        while d.time < T_END:
            t = d.time
            p, v, q, w = self.state()
            if self.lose and self.alive[self.lose[0]] and t >= self.lose[1]:
                self.alive[self.lose[0]] = False; self.events.append((round(t, 1), f'drone {self.lose[0]} lost (motors off)'))
            if t >= next_sense:
                for i in range(n):
                    if self.alive[i]: self.sense(i, p[i], q[i])
                next_sense += SENSE_DT
            if t >= next_comm:
                self.comms(t, p); next_comm += COMM_DT
                if len(self.know[n].reports) == len(self.tcells):
                    done_t = t; break
            if t >= next_plan and t > 2.5:
                for i in range(n):
                    if self.alive[i]: self.plan(i, t, p)
                next_plan += PLAN_DT
                if all(not self.alive[i] or (self.mode[i] == 'home' and self.fol[i] is not None and self.fol[i].done()) for i in range(n)):
                    if idle_since is None: idle_since = t
                    if t - idle_since > 3 * COMM_DT: break
                else:
                    idle_since = None
            p_ref = np.zeros((n, 3)); v_ref = np.zeros((n, 3))
            for i in range(n):
                p_ref[i, 2] = ALT[i] * min(1.0, t / 2.0)
                if self.fol[i] is None or t <= 2.5:
                    p_ref[i, :2] = self.home[i]
                else:
                    self.fol[i].step(dt, p[i, :2]); r, vr = self.fol[i].ref(); p_ref[i, :2] = r; v_ref[i, :2] = vr
                sp = np.linalg.norm(v_ref[i, :2])
                want = math.atan2(v_ref[i, 1], v_ref[i, 0]) if sp > 0.05 else self.yaw_ref[i] + 1.5 * dt
                e = (want - self.yaw_ref[i] + math.pi) % (2 * math.pi) - math.pi
                self.yaw_ref[i] += float(np.clip(e, -3.0 * dt, 3.0 * dt))
            ctrl = self.ctl(p, v, q, w, p_ref, v_ref, self.yaw_ref)
            for i in range(n):
                if not self.alive[i]: ctrl[i] = 0.0
            d.ctrl[:] = ctrl.ravel()
            mujoco.mj_step(m, d, nstep=substeps); k += 1
            touching = set()
            if d.ncon:
                for g1, g2 in d.contact.geom[:d.ncon]:
                    for a, o in ((g1, g2), (g2, g1)):
                        if a in self.col_ids and self.alive[self.col_ids[a]] and self.wall_geoms[o]:
                            touching.add(self.col_ids[a])
            for i in touching - self.touch_prev:
                self.wall_contacts += 1          # count contact onsets, not steps
                pp = d.qpos[self.qadr[i]:self.qadr[i] + 3]
                self.events.append((round(d.time, 1), f'drone {i} touches a wall at {pp[0]:.2f} {pp[1]:.2f} {pp[2]:.2f}'))
            self.touch_steps += len(touching); self.touch_prev = touching
            if self.record and k % 25 == 0:
                self.log['t'].append(d.time); self.log['p'].append(p.copy()); self.log['q'].append(q.copy())
                self.log['rep'].append(len(self.know[n].reports))
                self.log['rid'].append(sum(1 << int(tid) for tid in self.know[n].reports))   # which targets the operator has
        wall_s = time.perf_counter() - t0
        rep = self.know[n].reports
        errs = []
        for tid, srcs in rep.items():
            est = np.concatenate([np.array(e) for e in srcs.values()])
            errs.append(float(np.linalg.norm(est.mean(0) - self.txy[tid])))
        return dict(seed=self.seed, arm=self.arm_label, scen=self.scen, time=None if done_t is None else round(done_t, 1),
                    reported=len(rep), sim_time=round(d.time, 1), wall_time=round(wall_s, 1),
                    rt=round(d.time / wall_s, 1), wall_contacts=self.wall_contacts, wall_touch_s=round(self.touch_steps * dt, 2),
                    err_mean=round(float(np.mean(errs)), 3) if errs else None, err_max=round(float(np.max(errs)), 3) if errs else None,
                    llm_calls=self.llm_calls, llm_fallbacks=self.llm_fallbacks, changes=self.changes, events=self.events[:30])

    def save(self, path, res):
        np.savez_compressed(path, t=np.array(self.log['t']), p=np.array(self.log['p']), q=np.array(self.log['q']),
                            rep=np.array(self.log['rep']), rid=np.array(self.log['rid']), txy=self.txy, wall=self.b.wall, plan_wall=self.plan_wall,
                            known_wall=self.know[self.n].wall, miss=self.know[self.n].miss, res=json.dumps(res))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=3); ap.add_argument('--arm', default='greedy')
    ap.add_argument('--scen', default='nominal'); ap.add_argument('--out', default=None)
    a = ap.parse_args()
    R = Run(a.seed, a.arm, a.scen, record=a.out is not None)
    res = R.run()
    if a.out: R.save(a.out, res)
    print(json.dumps(res, indent=1))
