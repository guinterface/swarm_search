# swarm_search v2 pre-registration

Each entry is written before its compute starts and is not edited after runs start. Amendments go at the bottom with a time from `date`.

## G1 entry, written 2026-12-18 21:24 PST, before any MuJoCo code was run

- Rationale. v1 is a grid world with no flight dynamics, which a robotics reviewer discounts first. G1 checks the premise of v2, that real quadrotor dynamics can fly the v1 room sweep through the random buildings at a speed that leaves room for 50-building evaluations on one 8-core machine with no GPU by Sun 12-20. If this fails, the plan falls back to a 3D point-mass quadrotor model.
- Family. Physics-simulated quadrotors (MuJoCo, Crazyflie 2 model from mujoco_menagerie) with our own cascaded position, attitude and rate controller, following waypoints from the v1 planner.
- Setup fixed now. Building from v1 `sim.Building(seed=17)`, one grid cell = 0.5 m, walls 2.0 m tall extruded from the grid. Four drones fly the v1 fixed sweep (lawnmower waypoints per room block) at a commanded height of 1.0 m. Waypoints are joined by grid shortest paths through doors.
- Bars (all must hold for G1 to pass).
  1. No wall contact. Zero contacts between any drone geom and any wall geom over the whole flight.
  2. Altitude held. After take-off (first 3 s excluded), |z - 1.0 m| <= 0.2 m at every logged step for every drone.
  3. Speed. The full four-drone flight runs at least 5 times faster than real time in one process on iron-02, physics plus controller, with no rendering.
  4. Completion. Every drone reaches the end of its sweep plan.
- Check by eye. One rendered frame or a replay of the run is looked at before any number is reported.
- Deadline. Sat 2026-12-19 18:00 PST.

## Amendment 1, written 2026-12-18 21:28 PST, after development runs and before the official G1 run

Bars 1 to 4 are unchanged. Setup details decided during development (runs between 21:26 and 21:28 PST, seed 17, logged here so nothing is hidden):
- Moment limit. With menagerie's moment actuator limit (1e-5 N m per axis) the attitude loop cannot tilt the drone fast enough, and a 30 s test ended with drones on the floor (altitude error 1.0 m). The limit is raised to 1e-3 N m (ctrlrange 100 with gear 1e-5). For scale, a real Crazyflie 2 can make roughly 2.6e-3 N m of roll moment (our estimate from arm 0.0325 m and about 0.02 N of spare thrust per motor, general knowledge, not measured), so 1e-3 N m stays below the real airframe. Thrust limit (0.35 N), mass and inertia are menagerie's.
- Collision geometry. One 10 x 10 x 3 cm box per drone instead of menagerie's 32 convex meshes.
- Control rate 250 Hz, physics 500 Hz (RK4), as in menagerie's integrator choice.
- Launch. Drones start 1 m apart in room 0 and leave 6 s apart, the drone whose rooms are farthest first and drone 0 (whose block contains room 0) last. A drone pauses while an earlier-launched drone is within 0.7 m in front of it. Without this, a 60 s development run had drones touching each other (no wall contact).
- Flight speed cap 1.0 m/s, slowing to 0.25 m/s at path corners.
- Drone-drone contacts are also reported, though they are not a G1 bar.

## G0 entry, written 2026-12-18 21:30 PST, before any G0 code was run

- Rationale. The pre-mortem found that v1's 58/100 vs 100/100 result came from a baseline that never reassigned a lost drone's rooms, and that v1 assumes drones know instantly when a teammate is lost. If the adaptive advantage only exists against that weak baseline, the 3D build would demonstrate nothing. This is the cheapest check of the main claim, in the v1 2D sim, before more 3D work. (G1 ran first because the pre-mortem arrived after G1 had started; G1 does not depend on G0.)
- Family. Room-level coordination in the v1 2D grid sim (greedy allocator vs preprogrammed sweep), now with failure detection and a fair baseline.
- Setup fixed now. v1 buildings, seeds 0 to 99, 4 drones, 6 targets, drone 1 lost at step 80 (as v1). Both arms keep the shared map of seen cells (radio range is not limited in G0).
  - Heartbeat. Every live drone broadcasts each step. A drone silent for 5 steps is marked unknown, and its claimed work is released for reassignment only after 15 steps of silence. Both arms use the same rule, so neither arm learns of the loss instantly.
  - Fair sweep. The preprogrammed sweep uses the same waypoint skipping as the adaptive arm (a waypoint whose view has no unseen cell is dropped). After the 15-step timeout, the lost drone's remaining waypoints go to the survivor nearest (grid path distance) to the first of those waypoints. Two orderings are run, appended after the survivor's own plan, and inserted before it. The baseline is whichever has the lower median with one drone lost, so the baseline is the stronger one.
  - Adaptive. v1 greedy room allocator, with the lost drone's room counted as claimed until the 15-step timeout.
  - Also run and reported, without a bar. A temporary radio dropout, where drone 1 is silent from step 80 to 120 but keeps flying and sensing. Its observations reach the shared map only when it returns. If it returns to a room that another drone took over, it drops its claim.
- Metric. Steps until all 6 targets are seen (complete search). A run that does not finish by step 2000 counts as 2000 in the median.
- Bar. With one drone lost, the adaptive arm has a lower median complete-search time than the stronger fair sweep, on the same 100 seeds. Reported with the paired win count and the number of runs that find all targets.
- Pivot if not met. Look at replays to find why before building more 3D, and report it.
- Check by eye. One replay (GIF) of a lost-drone run, both arms, looked at before numbers are reported.

## G2 entry, written 2026-12-18 21:34 PST, before any G2 code was run

- Rationale. G0 showed that adaptive coordination beats a fair preprogrammed sweep by about 9 percent of median time in 2D with a known map. G2 tests whether that holds in the setting a reviewer cares about. Drones fly real 3D dynamics, do not know the building, see only through a camera, report each target's position to the operator at the entrance, and must cope with a lost drone and short radio range.
- Family. Physics-simulated quadrotors (G1 flight stack) with onboard ray-cast sensing, per-drone occupancy maps merged over a range-limited radio, and frontier-based task allocation.
- World. v1 buildings (seeds 100 to 149, not used in development), 0.5 m cells, 2 m walls, 6 targets on the floor in random room cells, 4 Crazyflies starting in room 0 as in G1, operator station at the start.
- Sensing (all by mj_ray / mj_multiRay against the MuJoCo walls).
  - Camera. Facing the direction of flight (yaw follows the velocity), 90 degree horizontal field of view, 6 m range. A floor cell is visible if a ray from the camera to the cell centre is not blocked. Each 0.2 s frame, a visible target is detected with probability p(d) = 0.5 (1 - d/6), d in metres. A blocked ray marks the cell it hits as wall.
  - Range sensors, modelled on the Crazyflie Multi-ranger deck. 4 horizontal rays (front, back, left, right of the body), 4 m range, marking free cells and walls only.
  - Position report of a target. Each detection gives an estimate with Gaussian error of standard deviation 0.05 d (an assumed noise model, not measured), and the report is the mean of a drone's estimates. Position error = distance from the report to the true target.
  - A cell counts as cleared for a drone when its accumulated miss probability (product of 1 - p(d) over its frames) is below 0.05.
- Radio. Range R (infinite or 8 m, straight line, walls ignored). Drones and the operator form a multi-hop network every 1 s. Connected drones merge maps (cells cleared, walls, claims, target reports). A target counts as reported when its report reaches the operator.
- Heartbeat. As in G0, in seconds. Silent for 2 s is unknown, its claim is released after 6 s, and on return duplicate claims are dropped.
- Arms.
  1. Preprogrammed sweep with takeover. Knows only the building's outer rectangle. The rectangle is split into 4 vertical strips, one per drone, each covered by a lawnmower at 3 m line spacing. Paths are planned on the drone's own map with unknown cells treated as free and replanned as walls appear. Waypoints in known walls or whose surrounding cells within 2 m are all cleared are skipped. After the release timeout, the nearest connected survivor takes over the lost drone's remaining waypoints, inserted before its own (the stronger ordering in G0).
  2. Adaptive greedy. Each drone picks the frontier cluster (known-free cells next to unknown or not-yet-cleared cells, grouped by connectivity) with the lowest path cost plus a 10 m penalty if another drone claims it, and broadcasts its claim.
  3. Language-model planner. Same as arm 2, but the choice of cluster is made by Claude Haiku through claude -p, given the same list of clusters (size, position, distance, claims) as text. Invalid answers fall back to arm 2 and are counted.
  - All arms return to the operator when they know of no uncleared reachable cell, and hold position after 600 s.
- Scenarios. nominal (R infinite), lost (drone 1 lost at 40 s, R infinite), radio (R = 8 m), lost+radio (both).
- Metric. Complete-search time = time when the operator holds reports of all 6 targets. Not finished by 600 s counts as 600 in the median. Also reported: completion count, mean and max position error, wall contacts.
- Bars.
  1. Adaptive greedy has a lower median complete-search time than the preprogrammed sweep in the lost scenario, over the 50 buildings.
  2. Adaptive greedy reports all 6 targets in at least 95 percent of lost runs (48 of 50).
  3. Language-model arm (10 buildings, seeds 100 to 109, nominal and lost only, because each choice is a model call). Its median complete-search time is lower than the preprogrammed sweep's in the lost scenario on those 10 buildings. If not, the language model stays out of the README.
  - The radio and lost+radio scenarios are reported without a bar.
- Check by eye. A rendered top view and one MuJoCo frame of at least one lost run per arm, before any number is reported.
- Deadline. Sun 2026-12-20 18:00 PST.

## G2 revision A, written 2026-12-18 22:01 PST, after development runs on seeds 0 to 29 and before any run on seeds 100 to 149

Project decision: the preprogrammed plan should be made from the floor plan, and the case that matters in real search and rescue should be tested, where the building differs from its plan. This replaces parts of the G2 entry above; anything not named here stands.
- Rationale. In G0 the gap closed to about 9 percent because the sweep had exactly the information the adaptive team had. Real floor plans are wrong in places (doors closed or blocked by debris, an opening the plan does not show). A plan made in advance can only replan around what it finds; a team that plans from its own camera map does not depend on the plan being right. If the adaptive team's advantage does not grow in this case, the claim is weak and the entry leads with whatever does hold.
- Changed arm 1. The preprogrammed sweep now gets the floor plan (rooms, walls, doors) and flies the v1 room sweep (rooms in boustrophedon order split into 4 contiguous blocks, lawnmower in each room), with waypoint skipping and heartbeat takeover as before. Its paths are planned on the floor plan, corrected by what its sensors see (a wall seen where the plan has a door blocks it; floor seen where the plan has a wall opens it). The outer-rectangle sweep is dropped. Arms 2 and 3 get no floor plan.
- New scenario changed. In the flown building, 2 doors of the plan are closed (picked at random per building, among doors whose closing keeps every room reachable), and 1 new 2-cell door is opened in a wall between two adjacent rooms that had no door. The plan and the change are fixed by the seed before any run.
- New scenario changed+lost. Both changed and lost (drone 1 lost at 40 s).
- Scenarios run. nominal, lost, changed, changed+lost, radio, lost+radio, for arms 1 and 2 on seeds 100 to 149.
- Common time limit. 180 s (development medians were 75 to 140 s). A run counts as found-by-limit if the operator holds all 6 reports by 180 s.
- Bars (replacing bars 1 and 2 of the G2 entry).
  1. changed. Greedy has a lower median complete-search time than the floor-plan sweep, and at least as many runs found-by-limit.
  2. changed+lost. Same two conditions.
  3. lost. Greedy finds all 6 targets (by 600 s) in at least 48 of 50 runs.
  - nominal, lost, radio and lost+radio medians and found-by-limit counts are reported without a bar.
- Language-model bar (bar 3 of the G2 entry) now uses the changed scenario on seeds 100 to 109 against the floor-plan sweep. Whether that run happens depends on model credits; if it does not run, the language model stays out of the README.
- Note on development. Development runs (seeds 0 to 29) changed the greedy cost: the claim penalty now falls linearly from 10 m at a claimed region to 0 at 8 m from it, because with the exact-region penalty the drones flew as a pack (seed 0, lost, 170 s). Wall marking from rays now uses the surface normal clamped into the hit box, and paths are replanned when they cross a newly seen wall. These were fixed before this entry.

## Amendment 2, written 2026-12-18 22:01 PST, before any run on seeds 100 to 149

- In the changed scenario the new door is opened first and then up to 2 plan doors are closed, each only if every room stays reachable. Buildings without a loop could otherwise close no door. Counted on seeds 100 to 149 before any run there (building generation only, no flight), this gives 2 closed doors in most buildings and 1 in the rest; the exact counts are printed by the run and reported.

## Amendment 3, written 2026-12-18 22:08 PST, before any run on seeds 100 to 149

Fixes to the floor-plan sweep found in development (seeds 0 to 5), both errors in my code, not tuning:
- Waypoints the sweep cannot reach on its map are now kept and retried as the map improves, instead of being dropped for good. Seed 3 changed had dropped two rooms reachable only through the new door before another drone found it.
- When a drone comes back in range after its waypoints were taken over, the owner keeps them and the taker drops them, and this happens only once both are in range. Before, both sides could drop the same waypoints and some were never flown.
- Known limit of the baseline, stated before the run. With an 8 m radio range, the sweep's 6 s takeover rule fires often because drones are out of range, not lost, so takeovers cascade. The radio scenarios have no bar, and their sweep numbers will be reported with this note.
- The language-model arm is not run in this batch. It is run later on seeds 100 to 109 only if model credits allow (PREREG revision A).

## Amendment 4, written 2026-12-18 22:09 PST, while the official G2 run (arms 1 and 2) is running, before any language-model run

- The language-model planner runs through the Codex CLI (codex exec, OpenAI model, default model of the installed CLI) instead of Claude Haiku. Reason: model availability and cost at the time; each claude -p call carries a large fixed prompt. The prompt (v2/planner_llm.py) gives the same 12 cheapest regions the greedy rule ranks, with distance, unsearched cells and nearby teammate claims, plus teammate contact status, and asks for one area as JSON. Invalid answers fall back to greedy and are counted.
- Its bar is unchanged (revision A): changed scenario, seeds 100 to 109, median lower than the floor-plan sweep's. It is also run on changed+lost on the same seeds and reported.

## G2b entry, written 2026-12-18 22:51 PST, before any run of the new sweep variants on any seed

Reason. In the official G2 run (seeds 100 to 149) the adaptive team beat the floor-plan sweep by only about 5 percent in the median when the plan was wrong, which is not a headline. The large gap under an 8 m radio (49 vs 12 found by 180 s) came mostly from the sweep's 6 s takeover rule, which treats drones that are only out of range as lost (noted in Amendment 3 before that run). G2b asks whether the adaptive team still wins clearly against the strongest fixed plan I can write when the radio does not reach every drone.
- Arms. greedy (unchanged). Three floor-plan sweeps that differ only in when a silent teammate's remaining waypoints are taken over. sweep, after 6 s of silence (as in G2). sweep_none, never; a lost drone's rooms stay unsearched. sweep_sched, only once the silent drone should have finished its own remaining plan, estimated as 1.3 times the straight-line length through its remaining waypoints at 1 m/s from the time its plan was last heard, plus 15 s. Code in v2/search3d.py (SCHED_SLACK, SCHED_MARGIN), fixed now and not tuned afterwards.
- Seeds. Development of the variants (bug checks only, no tuning of greedy or the constants above) on seeds 0 to 9. Evaluation on held-out seeds 150 to 199, never run before.
- Scenarios. radio (8 m), lost+radio (8 m, drone 1 lost at 40 s), and lost (full radio) for reference. Time limit for found-by-limit is 180 s, runs stop at 600 s, as in revision A.
- Bar G2b-1 (lost+radio). Greedy has a lower median complete-search time than each of the three sweeps, and at least as many runs found by 180 s as each of them.
- Bar G2b-2 (radio). Same two conditions.
- Headline rule, fixed now. The result is used as the lead claim of the entry and README only if, in lost+radio, greedy's found-by-180 count is at least 10 higher than the best sweep's, or its median is at least 25 percent lower than the best sweep's median. Otherwise the entry leads with complete search with zero wall contacts and full recovery after a drone loss, and the radio numbers are reported plainly.
- Reported without a bar. Paired win counts, completions by 600 s, wall contacts, report position error.

## Amendment 5, written 2026-12-18 23:09 PST, after the G2b bug check on seeds 0 to 9 and before any run on seeds 150 to 199

- The check (runs/g2b_dev.json) showed that when the radio splits the team, two drones that cannot hear each other both take over the same silent drone's waypoints (seed 4, drones 0 and 2 both took drone 1's 12 waypoints at 87 s). This makes the baseline weaker than it needs to be. sweep_sched now also uses a backup order fixed before take-off: the work of silent drone j goes only to the first drone after it in the order j+1, j+2, ... that the deciding drone believes is flying (heard within 2 s, or itself). This needs no radio. The timing rule and its constants are unchanged. sweep (6 s, nearest connected drone) and sweep_none are unchanged so that G2b still compares against the G2 baseline. This change can only help the baseline. Bars and the headline rule of the G2b entry are unchanged and are judged against the best of the three sweeps.

## G3b entry, written 2026-12-19 12:53 PST, before any language-model run on seeds 110 to 149

Project decision: the G3 result on 10 buildings is too small for the entry, so run the language-model arm on all 50 held-out buildings.
- Run. Arm llm (planner_llm.py unchanged since the G3 batch, Codex CLI default model), scenarios changed and changed+lost, seeds 110 to 149. Results are pooled with the G3 batch on seeds 100 to 109 (same code, same buildings, already run) to give 50 buildings. Sweep and adaptive numbers for the same seeds come from the official G2 run (runs/g2_official.json), not rerun.
- Bar G3b-1 (changed). The language model has a lower median complete-search time than the floor-plan sweep, and at least as many runs found by 180 s.
- Bar G3b-2 (changed+lost). Same two conditions.
- Headline rule, fixed now. The README leads with the language-model comparison only if, in changed+lost on the 50 buildings, its median is at least 20 percent lower than the sweep's and it is faster in at least 35 of 50 buildings. Otherwise the comparison is reported plainly further down.
- Reported without a bar. Comparison with the adaptive rule (paired wins, medians), model calls, invalid answers, wall contacts. If Codex runs out of credits mid-run, the finished buildings are reported as a partial result with that stated, and no bar is judged.

## Amendment 6, written 2026-12-19 23:12 PST, before any further G3b run

The G3b rerun (started 2026-12-19 19:55 on iron-01) hit the Codex usage limit during building 121. From then on every model call failed and the planner fell back to the adaptive rule, so seeds 121 to 149 (and the end of 121 to 123) were flown by the adaptive rule, not the language model (784 fallbacks in 1228 calls; seeds 110 to 120 had 0). The prompt and decision code are unchanged. Changes:
- A Codex usage-limit error now voids the flight (planner_llm.QuotaError) instead of counting as a planner fallback. Void flights are not recorded and are rerun when the limit resets. Other invalid answers still fall back and are counted, as before.
- Kept: seeds 110 to 120, both scenarios, 0 fallbacks (runs/g3b_partial.jsonl). Discarded and to be rerun: every flight on seeds 121 to 149 (kept as evidence in runs/g3b_attempt2_quota.json, never pooled).
- Bars, headline rule and seeds are unchanged. Until all 50 buildings are flown, the result is reported as partial with no bar judged, as the G3b entry says.

## Amendment 7, written 2026-12-19 23:51 PST, before any Claude-planner flight on held-out seeds (pivot rule set by the project lead)

- Trigger. If Codex is still refusing calls for its usage limit at Sun 2026-12-20 12:00 PST, or the Codex G3b result cannot be completed by Sun 2026-12-20 22:00 PST, the language-model comparison is flown again with Claude as the model, as arm llm_claude.
- Arm llm_claude. Same prompt, same 12 candidate areas, same parsing and fallback as llm (planner_llm.py); the only change is the call: claude -p with model claude-haiku-5-5 and no tools, with a copy of the environment. Smoke test on dev seed 0 only.
- Seeds. All 50 held-out buildings, seeds 100 to 149, scenarios changed and changed+lost (100 flights). Seeds 100 to 109 are flown again too, because those G3 flights used Codex and the two models are never mixed in one result.
- Bars and headline rule. The same as the G3b entry, applied to llm_claude against the sweep from runs/g2_official.json. A Claude usage-limit error voids a flight (Amendment 6 rule).
- If the trigger fires, the Codex flights already done are reported separately as a partial Codex result with no bar, and never pooled with llm_claude.

## G2c entry, written 2026-12-20 04:20 PST, before any sweep_expect run on seeds 150 to 199

Reason: both of two independent blind reviews (2026-12-20) say a fixed plan tells each drone where its teammates should be, so a baseline that treats "silent while the plan puts it within radio range" as lost would detect a loss sooner than sweep_sched.
- Arm sweep_expect (search3d.py, EXPECT_MARGIN = 4.0). After the 6 s release, a silent drone's remaining waypoints are taken over by the first flying drone after it in the fixed buddy order, but only if its plan-predicted position (walked along its last heard plan at 1/1.3 m/s) is within R - 4 m of this drone or a teammate it hears. Otherwise nothing is taken over.
- Development on seeds 0 to 9 only (three versions tried today, in this order: with the sched rule as fallback and no margin, the same with the 4 m margin, then no fallback with the 4 m margin; the last was best and is the one frozen here; found by 180 s on dev: sweep_expect 6/10, sweep_sched 9/10, greedy 8/10).
- Run: seeds 150 to 199, lost+radio only, compared with the greedy and sweep_sched rows already in runs/g2b_official.json (same code paths for those arms; not rerun).
- Bar G2c: greedy found180 >= sweep_expect found180 and greedy median < sweep_expect median. If not met, the README headline changes to name sweep_expect's number as the strongest plan.
