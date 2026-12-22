# v2 gate ledger (internal, not the README)

Bars are in ../PREREG.md. Each row was checked by eye on a frame or replay before it was written here.

## G1, 3D premise check (official run 2026-12-18 21:28 PST). PASSED
- Run `python3 fly.py --seed 17 --out runs/g1_seed17.npz`, result in `runs/g1_seed17.json`.
- 4 MuJoCo Crazyflies flew the v1 fixed sweep in building 17. Wall contacts 0, drone-drone contacts 0, floor contacts after 3 s 0.
- Max altitude error after 3 s 0.041 m (bar 0.2 m). Max horizontal tracking error 0.159 m.
- All four plans finished at 98.9 s of sim time. 99.9 s simulated in 12.96 s wall, 7.7 times real time in one process (bar 5).
- Eye check: `runs/g1_seed17_top.png` (paths go through doors), `_alt.png`, `_t40_close.png` (drone level in flight), `_t40_cam1.png` (onboard camera works).
- Setup changes made in development are in PREREG Amendment 1 (moment limit raised to 1e-3 N m, box collision, reversed launch order with a yield rule).

## G0, fair baseline in 2D (run 2026-12-18 21:31 PST). PASSED, smaller gain than v1
- Run `python3 g0.py --seeds 100`, result in `runs/g0.json`.
- Baseline = sweep with heartbeat takeover and waypoint skipping, insert ordering (the stronger of the two, median 125 vs 129 for append).

| Scenario (100 buildings) | Fair sweep, median steps | Adaptive, median steps | Adaptive faster (paired) | All found |
|---|---|---|---|---|
| All drones fly | 109.5 | 104.0 | 54 of 100 (2 ties) | 100 and 100 |
| Drone 1 lost at step 80 | 125.0 | 114.0 | 58 of 100 (1 tie), median saving 10.5 | 100 and 100 |
| Drone 1 radio dropout steps 80 to 120 | 120.0 | 114.0 | 63 of 100 (4 ties) | 100 and 100 |

- Bar (adaptive median lower with one drone lost) is met, 114 vs 125.
- What changed from v1. Against the fair baseline the sweep also finds every target (100 of 100, was 58 in v1), so the gain is about 9 percent of median time, not a completion gap. The README claim must be the time gain, not "the sweep fails".
- Eye check: `runs/g0_seed17_lost.gif`. Seed 17 is a case where the sweep wins (115 vs 123). The takeover happens at step 94 as designed, and an idle sweep drone (drone 0) waits at a door while drone 3 does the takeover alone, which is why the sweep loses on most other seeds.

## G2, 3D search in MuJoCo, floor-plan sweep vs adaptive team (run 2026-12-18 22:08 to 22:44 PST). ALL THREE BARS MET, small margins
- Run `python3 g2.py --seeds 100 150 --arms greedy sweep --scens nominal lost changed changed+lost radio lost+radio --out runs/g2_official.json --record --record-first 10`; evaluation `python3 eval_g2.py runs/g2_official.json`. Bars in PREREG revision A (22:01) and Amendments 2 and 3, all written before this run. Seeds 100 to 149, 4 drones, 6 targets, time limit 180 s for found-by-limit, runs stop at 600 s.
- Closed doors in the changed buildings: 2 in 45 buildings, 1 in 5 (Amendment 2 count).

| Scenario (50 buildings) | Sweep median s | Adaptive median s | Found by 180 s, sweep / adaptive | All found by 600 s, sweep / adaptive | Adaptive faster (paired) |
|---|---|---|---|---|---|
| nominal | 78.5 | 74.5 | 50 / 50 | 50 / 50 | 20 of 50 |
| lost (drone 1 at 40 s) | 87.0 | 83.5 | 47 / 50 | 50 / 50 | 29 of 50 |
| changed (plan wrong) | 82.5 | 78.5 | 49 / 49 | 50 / 49 | 32 of 50 |
| changed+lost | 92.5 | 91.5 | 47 / 48 | 50 / 49 | 27 of 50 |
| radio 8 m (no bar) | 344.5 | 120.5 | 12 / 49 | 45 / 50 | 42 of 50 |
| lost+radio 8 m (no bar) | 336.0 | 141.5 | 11 / 46 | 43 / 50 | 43 of 50 |

- Bar 1 changed: met (78.5 < 82.5, 49 >= 49). Bar 2 changed+lost: met (91.5 < 92.5, 48 >= 47). Bar 3 lost: met (50 of 50 >= 48).
- Wall contacts 0 in all 600 runs. Report position error, mean per scenario 0.05 to 0.10 m (median run 0.075 m), worst run mean 0.23 m, worst single report 0.89 m (sigma 0.05 d at up to 6 m). 22.8 simulated hours in total, median 6.2 times real time.
- The two adaptive misses are the same building (seed 143, changed and changed+lost). Rerun and top view `runs/dbg143_greedy_changed_top.png`: every free cell was cleared to the 95 percent rule (target cells left at 1.4 and 0.6 percent miss chance) and one target was still not seen. This is the stop rule, not a planning error. The sweep found it because it flew more frames over that cell.
- Radio rows. The gap is mostly the baseline's own takeover rule (Amendment 3 note): top view `runs/rec/101_sweep_radio_top.png` shows rooms flown 2 to 3 times because drones out of range are treated as lost. A sweep with no takeover would finish near its nominal time when nobody is lost. Not a claim.
- Eye checks: `runs/rec/101_greedy_lost_top.png`, `runs/rec/101_sweep_lost_top.png` (both complete, the lost drone's area covered by the others), replay page `replay/index.html` (seed 100 changed+lost, sweep 141 s, adaptive 74 s; one building, not representative of the median).
- What this means. With the floor plan and sensor-based replanning the fixed sweep is a strong baseline; the adaptive team is about 5 percent faster in the median when the plan is wrong, and finds everything when a drone is lost. That is not a headline number. The changed case did not open a large gap because the sweep sees a closed door with its own sensors and replans, which is the fair rule.

## G3, language-model planner (Codex CLI, PREREG Amendment 4), run 2026-12-18 22:48 to 23:05 PST. BAR MET (10 buildings)
- Run `python3 g2.py --seeds 100 110 --arms llm --scens changed changed+lost --out runs/g2_llm.json --record`; sweep and adaptive numbers for the same seeds come from the official G2 run.

| Scenario (seeds 100-109) | Sweep median s | Adaptive median s | Language model median s | Language model faster than sweep | All found by 180 s (sweep / adaptive / LM) |
|---|---|---|---|---|---|
| changed | 91.0 | 83.0 | 69.5 | 7 of 10 | 10 / 10 / 10 |
| changed+lost | 118.0 | 91.0 | 80.0 | 9 of 10 | 9 / 10 / 10 |

- Bar (changed, median lower than the floor-plan sweep): met, 69.5 vs 91.0 s.
- 404 model calls, 0 invalid answers (0 fallbacks to the rule), 0 wall contacts.
- Language model faster than the adaptive rule in 6 of 10 (changed) and 7 of 10 (changed+lost). Ten buildings are too few to say it beats the rule; no claim.
- Eye check: `runs/rec/105_llm_changed+lost_top.png` (100 s) and `runs/rec/105_sweep_changed+lost_top.png` (197 s); replay page with three panels, building chosen by rule (seed whose sweep minus LM gap in changed+lost is closest to the median gap of 28.5 s; seeds 100 and 101 tie at 15.5 s, lower seed taken), Playwright desktop and phone 0 errors.
- A fix made before the batch: planner_llm.py now closes stdin for `codex exec` (it waited for input otherwise). No change to the prompt or the decision rule.

## G2b, limited radio against the strongest preprogrammed plan (held-out seeds 150-199, run 2026-12-19 12:53 to 13:42 PST). Bar 1 and headline rule MET, bar 2 NOT MET
- Run `python3 g2.py --seeds 150 200 --arms greedy sweep sweep_none sweep_sched --scens lost+radio radio lost` (outputs written to /tmp after three attempts died on a full home quota, then copied to `runs/g2b_official.json`); evaluation `python3 eval_g2b.py runs/g2b_official.json`. Bars in the PREREG G2b entry and Amendment 5, written before the run.

| Scenario (50 buildings) | Adaptive median s / found by 180 s | Sweep, 6 s takeover | Sweep, no takeover | Sweep, scheduled takeover + backup order |
|---|---|---|---|---|
| lost+radio | 141.0 / 47 | 297.5 / 15 | 600 / 22 (23 complete) | 165.5 / 29 |
| radio | 120.0 / 49 | 311.5 / 18 | 97.0 / 49 | 93.0 / 47 |
| lost (full radio) | 82.5 / 50 | 91.5 / 49 | 106.0 / 32 (32 complete) | 106.0 / 49 |

- Bar G2b-1 (lost+radio): met. Adaptive median lower than each sweep and found-by-180 at least each.
- Headline rule: met through found-by-180, 47 against 29 for the best sweep (margin 18, rule 10). The median cut against the best sweep is 15 percent (rule 25), and adaptive is faster in 29 of 50 paired buildings against that sweep, so the claim is about finishing within the time limit, not about the median.
- Bar G2b-2 (radio, nobody lost): not met. The sweeps that ignore or wait out silence finish faster (93 and 97 s against 120 s). Why: when nobody is lost, a fixed partition never duplicates work, while the adaptive team out of radio range does not see its teammates' maps and searches some floor twice. What would make it work: give the adaptive team a starting split of the building (each drone begins in its own sector and only then picks freely), tested on new seeds with bars written first. Not run yet.
- 0 wall contacts in all 600 runs. One adaptive run did not finish (seed 160 radio, 5 of 6 reported).
- Eye check: `runs/rec/152_greedy_lost+radio_top.png` (121 s) and `runs/rec/152_sweep_sched_lost+radio_top.png` (176 s). The scheduled sweep leaves the lost drone's rooms until its schedule runs out; the adaptive team spreads over the free floor at once.

## G2b robustness check and G2c (written 2026-12-20 04:25 PST)

Asked by two independent blind reviews (2026-12-20). Held-out seeds 150 to 199, lost+radio.

Buildings with every person found by time T (of 50):

| arm | 120 s | 150 s | 180 s | 240 s | 300 s | 600 s |
|---|---|---|---|---|---|---|
| greedy (adaptive) | 5 | 35 | 47 | 50 | 50 | 50 |
| sweep_expect (G2c, new) | 12 | 19 | 31 | 46 | 49 | 50 |
| sweep_sched | 14 | 19 | 29 | 42 | 44 | 50 |
| sweep_none | 11 | 17 | 22 | 23 | 23 | 50 |
| sweep | 7 | 10 | 15 | 21 | 25 | 50 |

- The gap is not an artifact of the 180 s cutoff: the adaptive team leads from 150 s on and is the only arm at 50/50 by 240 s. Before 150 s the sweeps lead (fixed split, no duplicated work).
- Paired at 180 s. Against sweep_sched, only the adaptive team finished in 20 buildings and only the sweep in 2 (exact McNemar p = 0.0001). Against sweep_expect, 18 and 2 (p = 0.0004).
- G2c bar (PREREG G2c entry): greedy found180 47 >= sweep_expect 31, and median 141 s < 160.5 s. MET. sweep_expect had 0 wall contacts. It is now the strongest sweep at 180 s, so the README names 31 of 50.
- Why sweep_expect is not stronger: drones drift from their plan (detours around shut doors, slower than the nominal speed), so the plan-predicted position is often wrong. With a schedule fallback added it took over live drones' work and thrashed (dev seeds 0 to 9: up to 508 s). Without the fallback it misses losses whose predicted position never comes near a teammate.
- Note on the baselines. The sweep takeover code reads the true alive flags and positions of teammates it hears (search3d.py, takeover block). A real drone would know less, so this can only help the baselines.
- Review points not changed in the README: the radio-only result (sweeps faster with nobody lost, G2b bar 2 not met) stays in this file and not in the README, by the project's rule that the README lists positive results only; the README title now leads with loss and radio, where the headline comes from; the 0.075 m report error is labelled as following the assumed noise model; "cannot collide" became "never share a height".

## G3b, language-model planner on all 50 held-out buildings (written 2026-12-20 15:07 PST)

Codex, seeds 110 to 149 from runs/g3b_partial.jsonl (80 flights, finished 2026-12-20 10:39) pooled with seeds 100 to 109 from runs/g2_llm.json; sweep and greedy rows from runs/g2_official.json. The earlier attempt that hit the Codex usage limit is voided (Amendment 6, runs/g3b_attempt2_quota.json). The Claude pivot (Amendment 7) did not trigger. Evaluated with `python3 eval_g3b.py runs/g3b_partial.jsonl`.

| scenario | llm median | sweep median | greedy median | llm found180 | sweep found180 | llm faster than sweep | llm faster than greedy |
|---|---|---|---|---|---|---|---|
| changed | 72.5 | 82.5 | 78.5 | 50 | 49 | 33/50 | 28/50 |
| changed+lost | 81.5 | 92.5 | 91.5 | 50 | 47 | 36/50 | 30/50 |

- Bar G3b-1 (changed) MET. Bar G3b-2 (changed+lost) MET.
- Headline rule NOT met: median 11.9 percent lower than the sweep (needed 20), although faster in 36/50 (needed 35). So the README reports it as a plain comparison below the G2b/G2c headline.
- 1,935 model calls, 1 invalid answer (seed 134 changed), 0 wall contacts, 50/50 complete in both scenarios.
- Why it beats the adaptive rule in 30 of 50 buildings is not tested yet; the per-call choices were not saved (planner_llm.LOG stays in memory), so a direct test would log them and compare with the rule's choice on the same states.
- Simulated time pauses during a model call (planner called inside the step), about once per 15 s per drone, so latency is not in the times.
- Replay: the language-model panel is a new flight of building 100 (83 s; the pooled G3 flight took 97 s), because model answers vary between runs. Sweep and adaptive re-recordings match the official rows exactly (141 s, 74 s).

## Second blind review, decisions (written 2026-12-20 15:15 PST)

Reviews: two independent blind reviews (2026-12-20). Both keep the 47/50 vs 31/50 headline and the language-model comparison.
- Done: "No collisions" changed to "No wall contacts" (the evidence is wall contacts only). Intro corrected: the preprogrammed baseline gets the floor plan. Language-model disclosures added (picks among the 12 cost-ranked candidates, receives the report count, first 10 buildings flown before the 50-building registration, paired wins against the adaptive rule 28/50 and 30/50). New replay page radio.html for the headline experiment (building 152 by a stated rule, radio links drawn, captions explain what drones know and why reports arrive late). Replay 1 caption states the language-model flight is a separate flight (83 s vs 97 s pooled).
- Not done: the radio-only result (fixed plans faster with nobody lost) stays out of the README by the project's rule that the README lists positive results only. The hardware line stays as decided; it claims no real flight. Per-drone destination markers and searched-area overlay in the replay were not added (time; captions explain the decision rule instead).
