# Search drones that keep going when a teammate is lost, the radio is short and the building is not what its floor plan says

Simulation only. No real drones were flown.

A team of four Crazyflie 2 quadrotors searches a building for six people and reports where each one is to an operator at the entrance. The adaptive planners are given no map (the preprogrammed baseline gets the floor plan). Each drone builds its own map from its camera and range sensors, shares it with teammates over a short-range radio, and decides where to search next. In flight the building differs from the floor plan (doors that are shut, an opening the plan does not show), a drone can be lost without warning, and the radio does not reach every drone.

The same team is flown with three planners, all on the same simulated aircraft and sensors.

- **Preprogrammed plan.** Before take-off the floor plan is split into one block of rooms per drone, and each drone flies a lawnmower path through its rooms. It replans around what its sensors show (a shut door, an unexpected opening) and takes over the waypoints of a teammate that has gone silent.
- **Adaptive team.** No floor plan. Each drone picks the next 3 m area of unsearched floor it can reach, weighing flight distance against areas its teammates have already claimed.
- **Language-model planner.** The same choice is made by a language model. It is given, as text, the 12 candidate areas the adaptive rule ranks cheapest (with distance, unsearched floor and nearby teammate claims), teammate status and how many people have been reported, and answers with one area. Invalid answers fall back to the adaptive rule and are counted.

![Top view of building 152: adaptive team against two preprogrammed plans](v2/media/replay_152.gif)

Top view of building 152 with an 8 m radio and one drone lost at 40 s (x marks where it went down). Each drone draws its path in its own colour; dashed grey lines join drones that can hear each other or the operator. A person turns from an open orange ring to a filled green dot when its report reaches the operator at the entrance (black square). The adaptive team (left) has all six reported at 121 s; at that moment the two strongest preprogrammed plans have reported one and none, and they finish at 176 s and 203 s.

## What the team does (held-out buildings, never used to tune anything)

![Buildings with every person reported against time, five planners](v2/media/fig_found_vs_time.png)

- **Losing a drone with a short radio.** With an 8 m radio that does not reach every drone and one drone lost 40 s in, the team found every person within 3 minutes in 47 of 50 buildings, and in all 50 within 4 minutes. The strongest preprogrammed plans we could write reached 31 of 50 within 3 minutes. One takes over a silent teammate's rooms as soon as its plan says it should be within radio range; another waits until the teammate should have finished and hands its rooms to a fixed backup drone. Against the first of these, the adaptive team finished in time in 18 buildings where the plan did not, and the plan in 2 where the team did not.
- **Losing a drone with full radio.** Every person found in all 50 buildings when a drone is lost 40 s into the search, with no plan and no operator input. The lost drone is noticed by heartbeat (silent for 2 s) and its area is released to the others (silent for 6 s).
- **No wall contacts.** No drone touched a wall in any of 1,200 flights, including buildings whose doors were shut or moved after the plan was made.

![Floor plan given to the baseline and the building actually flown](v2/media/fig_setup.png)

How a building differs from its floor plan (building 100). The preprogrammed baseline plans on (a); the drones fly in (b), where doors the plan shows as open are shut (orange) and an opening the plan does not show is present (blue).

## Language-model planner

On the same 50 held-out buildings with a wrong floor plan (a shut door, an opening the plan does not show), the language-model planner found every person in every building, with and without a drone lost. Pre-registered comparison with the preprogrammed plan, seeds 100 to 149:

| Building differs from plan | Language model, median | Preprogrammed plan, median | Language model faster in |
|---|---|---|---|
| Nobody lost | 72.5 s | 82.5 s | 33 of 50 buildings |
| One drone lost at 40 s | 81.5 s | 92.5 s | 36 of 50 buildings |

Its median was also below the adaptive rule's (78.5 s and 91.5 s), and it was faster than the adaptive rule in 28 and 30 of the 50 buildings. The first 10 buildings (seeds 100 to 109) were flown before this 50-building comparison was registered; the other 40 were flown after. Over 1,935 model calls, one answer was invalid and fell back to the adaptive rule. No wall contacts. The model is called only when a drone needs a new area, about once every 15 seconds per drone. Simulated time pauses while a call runs, so model latency is not counted in the search times; a real system would need the answer within that interval.

![Language-model planner against the preprogrammed plan, one point per building](v2/media/fig_llm.png)

Each point is one building; points below the diagonal are buildings where the language-model planner reported everyone sooner.

![Top view of building 100: preprogrammed plan, adaptive team and language-model planner](v2/media/replay_100.gif)

Building 100 with a wrong floor plan and one drone lost: preprogrammed plan, adaptive team and language-model planner. The language-model panel is a separate flight, since the model's answers vary from run to run.

## How it is built

- **Hardware.** The project uses the 25 drones built for Stanford DroneHacks. Every result on this page comes from simulation; no swarm flight with those drones is claimed here.
- **Flight.** MuJoCo 4.2 with the Crazyflie 2 model from mujoco_menagerie (MIT). Physics at 500 Hz, a geometric attitude controller and position loop at 250 Hz, motor thrust and body moments as inputs. Paths are smoothed and flown with speed limits at corners. Each drone holds its own altitude layer (0.7 to 1.3 m), so the drones never share a height; air flow between drones is not simulated.
- **Sensing.** A forward camera with a 90 degree field of view and 6 m range. The chance of seeing a person in one frame falls with distance, and a floor cell counts as searched when the chance that a person there was missed is below 5 percent. Each sighting carries position noise that grows with distance (standard deviation 5 percent of range, an assumed model), and the operator averages the reports; the averaged positions landed a median of 0.075 m from each person. Four range rays of 4 m, like a Multi-ranger deck, mark walls. Walls are found by ray casting in the MuJoCo scene, not read from the map.
- **Radio.** Drones within range merge their maps, claims and reports once per second, and messages hop through teammates to the operator. A drone silent for 2 s is marked unknown, and after 6 s its work is released.
- **Buildings.** Random 4 by 3 room layouts with random doors. In the changed buildings, one new door is opened and up to two doors of the plan are shut, keeping every room reachable.

## Method

Every bar was written in `PREREG.md` before the run it judges, with timestamps. Development used seeds 0 to 99, and all reported numbers come from held-out seeds 100 to 199. Each gate result, including the ones that did not go as hoped, is in [`v2/RESULTS.md`](v2/RESULTS.md); the bars are in [`PREREG.md`](PREREG.md).

## Run it

```
cd v2
python3 search3d.py --seed 100 --arm greedy --scen changed+lost --out runs/x.npz
python3 render_search.py runs/x.npz
python3 g2.py --seeds 100 150 --arms greedy sweep --scens lost changed --out runs/batch.json
python3 make_figs.py --gif      # every figure on this page, from the logged runs in v2/runs
```

Two interactive 3D replay pages show the same flights in the browser: [`v2/replay/radio.html`](v2/replay/radio.html) (short radio, one drone lost) and [`v2/replay/index.html`](v2/replay/index.html) (wrong floor plan, one drone lost, with the language-model planner; that panel is a separate flight, since the model's answers vary from run to run). Rebuild with `python3 export_replay.py <runs> --out replay/data.json && cd replay && python3 build.py` (for the radio page, `--out replay/data_radio.json` and `python3 build.py data_radio.json radio.html`).

## Earlier version

The top folder holds the first version, a 2D grid simulation of the same comparison (`sim.py`, `run_eval.py`, `results/`).

## Limits

This is a simulation. The sensor model is simple (no lighting, no occlusion by people, no false detections), air flow between drones is not modelled, and the radio is a range disk. The aim is a working, checkable system on which the planners can be compared fairly, not a claim about real flight.
