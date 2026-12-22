"""Language-model planner for the 'llm' arm: picks the next frontier region for one drone.

The model sees the same information the greedy rule uses (regions with distance, unsearched cells,
claims by teammates, the claim penalty) plus the drone's state, as text, and answers with JSON.
It runs through the Codex CLI (`codex exec`) in an empty directory. Invalid answers fall back to the
greedy choice and are counted.
"""
import json, os, re, subprocess
import numpy as np

WORKDIR = '/tmp/swarm_codex_planner'
LOG = []


class QuotaError(RuntimeError):
    """Codex refused the call for its usage limit. The run is void (not a planner fallback) and is rerun later."""

PROMPT = """You are the planner for a team of {n} search drones inside a building nobody has a map of.
The drones look for 6 people on the floor and must report each one's position to the operator at the entrance.
Time {t:.0f} s. Drone {i} needs its next area. It is at x={x:.1f} m, y={y:.1f} m.
Teammates: {mates}
Targets already reported to the operator: {nrep} of 6.
Candidate areas (3 m by 3 m squares that still have unsearched floor this drone can reach):
{rows}
"distance" is the flight distance from drone {i}; "cells" is the unsearched floor in the area (0.25 m^2 each);
"near_claims" says how close the area is to areas teammates are already searching.
Pick the one area this drone should search next so the whole team finds and reports all 6 people as fast as possible.
Answer with JSON only, like {{"area": "a3", "why": "short reason"}}."""


def claude_env():
    env = dict(os.environ)
    return env


def make(model=None, top=12, backend=None):
    """backend 'codex' (G3/G3b) or 'claude' (Amendment 7 pivot arm llm_claude); default from env LLM_BACKEND."""
    backend = backend or os.environ.get('LLM_BACKEND', 'codex')
    os.makedirs(WORKDIR, exist_ok=True)

    def llm(i, t, regs, cost, others, cell, run):
        ranked = sorted(cost, key=cost.get)[:top]
        names = {f'a{k}': r for k, r in enumerate(ranked)}
        rows = []
        for nm, r in names.items():
            c = run.region_centre(r)
            near = [f'drone {j}' for o, j in others.items() if np.linalg.norm(c - run.region_centre(o)) < 8.0]
            rows.append(f'  {nm}: centre ({c[0]:.1f}, {c[1]:.1f}) m, distance {regs[r][0] * 0.5:.1f} m, cells {regs[r][2]}, '
                        f'near_claims {", ".join(near) if near else "none"}')
        K = run.know[i]
        mates = []
        for j in range(run.n):
            if j == i: continue
            silent = t - K.heard[j]
            st = 'silent %.0f s (lost or out of radio range)' % silent if silent >= 2.0 else 'in contact'
            cl = K.claims.get(j, (None, 0))[0]
            mates.append(f'drone {j} {st}' + (f', searching around ({run.region_centre(cl)[0]:.1f}, {run.region_centre(cl)[1]:.1f})' if cl is not None and silent < 6.0 else ''))
        p = PROMPT.format(n=run.n, t=t, i=i, x=(cell[0] + 0.5) * 0.5, y=(cell[1] + 0.5) * 0.5, mates='; '.join(mates),
                          nrep=len(run.know[run.n].reports), rows='\n'.join(rows))
        run.llm_calls += 1
        out = ''
        try:
            if backend == 'claude':
                cmd = ['claude', '-p', p, '--model', model or 'claude-haiku-5-5', '--tools', '']
                pr = subprocess.run(cmd, capture_output=True, text=True, timeout=90, cwd=WORKDIR, stdin=subprocess.DEVNULL, env=claude_env())
            else:
                cmd = ['codex', 'exec', '--skip-git-repo-check'] + (['-m', model] if model else []) + [p]
                pr = subprocess.run(cmd, capture_output=True, text=True, timeout=90, cwd=WORKDIR, stdin=subprocess.DEVNULL)
            if 'usage limit' in (pr.stdout + pr.stderr) or 'limit reached' in (pr.stdout + pr.stderr).lower():
                raise QuotaError(pr.stderr[-300:])
            out = pr.stdout
            m = re.findall(r'\{[^{}]*"area"[^{}]*\}', out)
            nm = json.loads(m[-1])['area']
            if nm in names:
                LOG.append(dict(seed=run.seed, t=round(t, 1), drone=i, area=nm, greedy=ranked[0] == names[nm], fallback=False))
                return names[nm]
        except QuotaError:
            raise
        except Exception as e:
            out = f'error {e}'
        run.llm_fallbacks += 1
        LOG.append(dict(seed=run.seed, t=round(t, 1), drone=i, fallback=True, raw=out[-200:]))
        return ranked[0]

    return llm
