"""Room allocators for the adaptive mode. Each takes the state dict from sim.run
and returns the room index the idle drone should search next."""
import json, os, re, subprocess

# Run the model headless with a copy of the environment.
_ENV = dict(os.environ)

LOG = []


def greedy(s):
    left, claimed, dist = s['rooms_left'], set(s['claimed'].values()), s['dist']
    free = [r for r in left if r not in claimed]
    if free:
        return min(free, key=lambda r: dist[r])
    return max(left, key=lambda r: left[r] / (1 + dist[r]))  # help the room with most work left


PROMPT = """You coordinate {n} search drones inside a building made of rooms on a grid.
Drone {drone} has just finished its room and is at cell {pos}. Step {t}.
Rooms that still have unsearched cells (room id: unsearched cells, flight distance from this drone, room centre):
{rooms}
Rooms other drones are already searching: {claimed}
Pick the one room this drone should search next so the whole building is searched as fast as possible.
Answer with JSON only, like {{"room": 5, "why": "short reason"}}."""


def llm(s, n=4, model="haiku"):
    rooms = "\n".join(f"  {r}: {s['rooms_left'][r]} cells, distance {s['dist'][r]}, centre {s['room_centers'][r]}"
                      for r in sorted(s['rooms_left']))
    claimed = ", ".join(f"drone {j} -> room {r}" for j, r in s['claimed'].items()) or "none"
    p = PROMPT.format(n=n, drone=s['drone'], pos=s['pos'], t=s['t'], rooms=rooms, claimed=claimed)
    try:
        out = subprocess.run(["claude", "-p", "--model", model, p], capture_output=True, text=True, timeout=90, env=_ENV).stdout
        m = re.search(r"\{.*\}", out, re.S)
        r = int(json.loads(m.group(0))["room"])
        if r in s['rooms_left']:
            LOG.append(dict(t=s['t'], drone=s['drone'], room=r, raw=out.strip()[:300], fallback=False))
            return r
    except Exception as e:
        out = f"error {e}"
    r = greedy(s)
    LOG.append(dict(t=s['t'], drone=s['drone'], room=r, raw=out.strip()[:300], fallback=True))
    return r
