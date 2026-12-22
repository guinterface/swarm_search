"""Multi-drone indoor search in a 2D grid building.

Drones fly 1 cell per step and see every cell within radius R that has a clear
line of sight (walls block). Targets are hidden in random free cells. A run ends
when every target has been seen, or at T_MAX steps.

Two ways to coordinate the drones are compared:
  sweep    : a plan fixed before take-off. Rooms are split into contiguous
             blocks, one block per drone, and each drone flies a lawnmower path
             through its rooms. Nobody changes plan during the flight.
  adaptive : a central allocator gives each idle drone one room at a time, using
             the shared map of what has already been seen. The allocator is
             either a greedy rule or a language model (see allocators.py).
"""
from collections import deque
import random
import numpy as np

R = 4          # sensing radius in cells
T_MAX = 2000


class Building:
    def __init__(self, seed, rooms_x=4, rooms_y=3, room=10):
        rng = random.Random(seed)
        self.room = room
        W, H = rooms_x * (room + 1) + 1, rooms_y * (room + 1) + 1
        self.W, self.H = W, H
        wall = np.ones((H, W), bool)
        self.room_of = -np.ones((H, W), int)
        self.rooms = []  # list of (x0, y0, x1, y1) interior, inclusive
        for j in range(rooms_y):
            for i in range(rooms_x):
                x0, y0 = 1 + i * (room + 1), 1 + j * (room + 1)
                wall[y0:y0 + room, x0:x0 + room] = False
                self.room_of[y0:y0 + room, x0:x0 + room] = len(self.rooms)
                self.rooms.append((x0, y0, x0 + room - 1, y0 + room - 1))
        # doors: random spanning tree over the room grid, plus a few extra loops
        edges = []
        for j in range(rooms_y):
            for i in range(rooms_x):
                if i + 1 < rooms_x: edges.append(((i, j), (i + 1, j)))
                if j + 1 < rooms_y: edges.append(((i, j), (i, j + 1)))
        rng.shuffle(edges)
        parent = {}
        def find(a):
            while parent.get(a, a) != a: a = parent[a]
            return a
        doors = []
        for a, b in edges:
            if find(a) != find(b):
                parent[find(a)] = find(b); doors.append((a, b))
            elif rng.random() < 0.3:
                doors.append((a, b))
        for (i, j), (k, l) in doors:
            if k == i + 1:   # vertical wall between (i,j) and (i+1,j): 2-cell door
                x = (i + 1) * (room + 1); y = 1 + j * (room + 1) + rng.randrange(room - 1)
                wall[y:y + 2, x] = False; self.room_of[y:y + 2, x] = j * rooms_x + i
            else:
                y = (j + 1) * (room + 1); x = 1 + i * (room + 1) + rng.randrange(room - 1)
                wall[y, x:x + 2] = False; self.room_of[y, x:x + 2] = j * rooms_x + i
        self.wall = wall
        self.free = [(x, y) for y in range(H) for x in range(W) if not wall[y, x]]
        self._vis = {}
        self._dist = {}

    def visible(self, c):
        """Cells seen from cell c (radius R, walls block the line of sight)."""
        if c in self._vis: return self._vis[c]
        x0, y0 = c; out = []
        for dy in range(-R, R + 1):
            for dx in range(-R, R + 1):
                x, y = x0 + dx, y0 + dy
                if dx * dx + dy * dy > R * R or not (0 <= x < self.W and 0 <= y < self.H) or self.wall[y, x]:
                    continue
                n = max(abs(dx), abs(dy)); ok = True
                for s in range(1, n):
                    xi, yi = round(x0 + dx * s / n), round(y0 + dy * s / n)
                    if self.wall[yi, xi]: ok = False; break
                if ok: out.append((x, y))
        self._vis[c] = out
        return out

    def dist_from(self, goal):
        """BFS distance field to goal (4-connected)."""
        if goal in self._dist: return self._dist[goal]
        d = np.full((self.H, self.W), 10 ** 9, int); gx, gy = goal; d[gy, gx] = 0
        q = deque([goal])
        while q:
            x, y = q.popleft()
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if not self.wall[ny, nx] and d[ny, nx] > d[y, x] + 1:
                    d[ny, nx] = d[y, x] + 1; q.append((nx, ny))
        self._dist[goal] = d
        return d

    def step_toward(self, c, goal):
        if c == goal: return c
        d = self.dist_from(goal); x, y = c
        return min(((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1), c), key=lambda p: d[p[1], p[0]])

    def lawnmower(self, r):
        x0, y0, x1, y1 = self.rooms[r]; pts = []; row = 0
        for y in range(y0 + R // 2, y1 + 1, 2 * R - 1):
            xs = [x0 + R // 2, x1 - R // 2]
            pts += [(x, y) for x in (xs if row % 2 == 0 else xs[::-1])]; row += 1
        return pts


def run(seed, mode, n_drones=4, n_targets=6, allocator=None, lose=None, record=False):
    """mode 'sweep' or 'adaptive'. lose = (drone index, step) removes one drone mid-run.
    Returns dict with time to find all targets (None if not all found), found count, frames."""
    b = Building(seed)
    rng = random.Random(seed + 1000)
    interior = [(x, y) for (x, y) in b.free if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in b.rooms)]
    targets = set(rng.sample(interior, n_targets))  # never in a doorway
    start = (1, 1)
    pos = [start] * n_drones
    alive = [True] * n_drones
    seen = np.zeros((b.H, b.W), bool)
    found = set()
    unseen_in_room = lambda r: [(x, y) for (x, y) in b.free if b.room_of[y, x] == r and not seen[y, x]]
    nR = len(b.rooms)
    # sweep plan: rooms in boustrophedon order, split into contiguous blocks
    order = []
    rx = 4
    for j in range(nR // rx):
        row = list(range(j * rx, (j + 1) * rx)); order += row if j % 2 == 0 else row[::-1]
    blocks = [order[k * nR // n_drones:(k + 1) * nR // n_drones] for k in range(n_drones)]
    plan = [[w for r in blk for w in b.lawnmower(r)] for blk in blocks]
    assign = [None] * n_drones
    frames = []
    calls = 0
    for t in range(T_MAX):
        for i in range(n_drones):
            if alive[i]:
                for (x, y) in b.visible(pos[i]):
                    seen[y, x] = True
                    if (x, y) in targets: found.add((x, y))
        if record and (t % 2 == 0 or len(found) == n_targets):
            frames.append((t, list(pos), list(alive), seen.copy(), set(found), list(assign)))
        if len(found) == n_targets:
            return dict(time=t, found=len(found), frames=frames, b=b, targets=targets, calls=calls)
        if lose and t == lose[1]: alive[lose[0]] = False
        for i in range(n_drones):
            if not alive[i]: continue
            if mode == 'sweep':
                while plan[i] and (plan[i][0] == pos[i]):
                    plan[i].pop(0)
                if plan[i]: pos[i] = b.step_toward(pos[i], plan[i][0])
                continue
            # adaptive: finish the assigned room, then ask the allocator for the next one
            if assign[i] is not None and not unseen_in_room(assign[i]): assign[i] = None
            if assign[i] is None:
                left = {r: len(unseen_in_room(r)) for r in range(nR)}
                left = {r: n for r, n in left.items() if n > 0}
                if not left: continue
                state = dict(drone=i, pos=pos[i], t=t, rooms_left=left,
                             room_centers={r: ((b.rooms[r][0] + b.rooms[r][2]) // 2, (b.rooms[r][1] + b.rooms[r][3]) // 2) for r in left},
                             claimed={j: assign[j] for j in range(n_drones) if j != i and alive[j] and assign[j] is not None},
                             dist={r: int(b.dist_from(((b.rooms[r][0] + b.rooms[r][2]) // 2, (b.rooms[r][1] + b.rooms[r][3]) // 2))[pos[i][1], pos[i][0]]) for r in left})
                assign[i] = allocator(state); calls += 1
            # inside the room: fly to the nearest lawnmower waypoint that would still reveal unseen cells
            wps = [w for w in b.lawnmower(assign[i]) if any(not seen[y, x] for (x, y) in b.visible(w))]
            if wps:
                goal = min(wps, key=lambda w: b.dist_from(w)[pos[i][1], pos[i][0]])
            else:
                cells = unseen_in_room(assign[i])
                goal = min(cells, key=lambda c: b.dist_from(c)[pos[i][1], pos[i][0]])
            pos[i] = b.step_toward(pos[i], goal)
    return dict(time=None, found=len(found), frames=frames, b=b, targets=targets, calls=calls)
