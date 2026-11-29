# Full sweep: simlingo_nmpc on all 220 Bench2Drive routes

Run 25 Nov 2026, 01:34–09:15 (7 h 41 min), one try per route, on commit `23e6e11` plus the uncommitted fixes for
routes 80, 66 and 73 (`working_tree.diff`: debris driven over, yielding to emergency vehicles, the lane band cut at
the row, the way-round corridor eased where the car is). Same settings as the 44-route sweeps:

```
scripts/run_bench2drive.sh --agent simlingo_nmpc --routes <r> --tries 1 --no-cot --fast --video   # 30 s at rest / 70 s total, 10 min cap
```

Rerun: `bash scenario_sweep_220/run_all.sh` (skips routes with a result). Rebuild the data: `python3 tools/collect.py`
(runs.json), `python3 tools/classify.py` (causes.json).

## Summary

| | simlingo_nmpc | PDM-Lite |
|---|---|---|
| Driving score, all 220 (no result = 0) | **81.4** | 93.1 |
| Success rate, all 220 | **66.8 %** (147) | 88.6 % (195) |
| On the 211 routes PDM-Lite has a result for | 81.2, 140 pass | **97.0**, 195 pass |
| Mean route completion | 89.1 % | 99.4 % |
| The 44 dev routes (one per type) | 89.6, 36 pass (24 Nov: 84.8, 31) | — |

- **Since the sweep (26-28 Nov updates below):** with each rerun route's latest run in place of its sweep result, about
  **87.2 and 169 pass (76.8 %)** over the 220 (27-28 Nov: 85.3, 159, 72.3 %). The 28 Nov lane-following round took 10
  more sweep failures to a pass (69, 99, 140, 145, 146, 151, 152, 173, 180, 121). Averaging the repeated runs of
  28 Nov instead of taking the latest gives the same: 87.2, 168.4 pass (76.6 %). Single runs, so rough.
- **9 of 44 types pass all five routes**, including ControlLoss (5/5 after the debris fix), InvadingTurn and
  SignalizedJunctionLeftTurnEnterFlow, where PDM-Lite does not.
- **Better than PDM-Lite on 10 routes** (72, 75, 76, 81, 137, 143, 144, 156, 199, 210), worse on 69.
- **73 failures.** Four causes cover 59 of them (below): junction gap decisions (20), waiting for good to overtake
  against oncoming traffic (14), collisions in plain lane following (18 with pedestrians), and waiting for good at a
  junction (10).
- One hang (route 138, cut off at 10 min, as route 136 hung on 15 Nov); one agent crash (route 170).
- Against the 24 Nov sweep on the 44 dev routes: 8 now pass that failed then (73, 10, 208, 136, 63, 80, 66, 117)
  and 3 fail that passed then (4, 17, 114). A pass or fail of one route is weak evidence; a type's five are better.

## Update, 26 Nov: changes made after the sweep (25 Nov) and their test runs

Four changes, all uncommitted on top of the code that ran the sweep (`git diff` against `working_tree.diff`). Each was
tried on the failed routes it aims at, plus routes that passed, one run per route (`results/pdmgap/run_<name>.sh`, logs
`results/pdmgap/r<route>_<name>.log`).

| Change | Where | Aimed at |
|---|---|---|
| **Bikes and pedestrians never gone ahead of**: a bike or pedestrian on the path holds the car behind where it takes up the path ("waiting until it is across"), and it never commits past one | `crossing.cpp` (`Way::vulnerable`) | VehicleTurningRoute (A/C: 17, 48, 88, 89, 90), bike/pedestrian routes |
| **Wait point judged on plain boxes**: the clear wait point uses the crosser's body + fixed margin, not the box grown with forecast time, so the car waits at the stop line where the stop counts (the gap itself is still judged on grown boxes) | `crossing.cpp` (`Spot::plain`) | D: 209, 214, 215 (stood 7 m short of the sign for good) |
| **Close up on a stopped car**: SimLingo asking to stop 6-30 m behind a stopped car in the lane, with no stop line, light, pedestrian or bike in between, is overridden so the car moves up behind it (v2: measured along the path, stop lines behind the car ignored) | `simlingo_nmpc_agent.py` (`_close_up`, `CLOSE_GAP`) | BlockedIntersection 21, 200, 49 (the blocker is only removed once the car is within 13 m) |
| **`assume_unseen` option**: whether a way round through the oncoming lane also waits for a car assumed at the edge of sight. **Default still on**; `ASSUME_UNSEEN=0` turns it off for trials | `overtake.cpp`, `shared_param.hpp`, `expertctl.cpp`, agent | B: the two-way overtakes |

### Results on the sweep's failed routes

Default settings (`assume_unseen` on), latest run of each route. Bold: now passes.

| Route | Type | Sweep | Now | Run | Notes |
|---|---|---|---|---|---|
| 17 | VehicleTurningRoute | 60 | **100** | vru1 | |
| 48 | VehicleTurningRoute | 60 | **100** | vru1 | |
| 89 | VehicleTurningRoute | 60 | **100** | vru1 | |
| 90 | VehicleTurningRoute | 60 | **100** | vru1 | |
| 88 | VehicleTurningRoute | 32.9 | 60 | vru1 | still a vehicle collision, now on a merge |
| 57 | CrossingBicycleFlow | 39.2 | **100** | vru1 | |
| 18 | VehicleTurningRoutePedestrian | 25 | **100** | vru1, waitline1 | passed twice |
| 92 | VehicleTurningRoutePedestrian | 21.9 | 21.9 | vru1 | unchanged: stands on "cross: clear", SimLingo stop 0.92 |
| 145 | ParkingCrossingPedestrian | 50 | 50 | vru1 | pedestrian still hit (in plain lane following, not a crossing) |
| 146 | DynamicObjectCrossing | 50 | 50 | vru1 | the same |
| 214 | NonSignalizedJunctionLeftTurnEnterFlow | 21.2 | **100** | waitline1 | |
| 216 | NonSignalizedJunctionLeftTurnEnterFlow | 60 | **100** | waitline1 | |
| 209 | NonSignalizedJunctionLeftTurnEnterFlow | 30.9 | 33.7 | waitline1 | now gets further (56 %), then hit and stuck |
| 215 | NonSignalizedJunctionLeftTurnEnterFlow | 24.9 | 35.5 | waitline1 | the same (59 %) |
| 12 | NonSignalizedJunctionLeftTurn | 23.8 | 34.0 | waitline1 | still stands on "cross: clear", out of time |
| 198 | NonSignalizedJunctionLeftTurn | 23.4 | 23.4 | waitline1 | unchanged |
| 62 | VanillaNonSignalizedTurnEncounterStopsign | 60 | **100** | waitline1 | |
| 200 | BlockedIntersection | 47.6 | **100** | closeup2 | v1 still stood (47.6) |
| 21 | BlockedIntersection | 30.5 | 30.5 | closeup1, 2 | unchanged: "blocker: oncoming traffic", SimLingo stop 0.99 |
| 49 | BlockedIntersection | 0.0 | 0.0 | closeup1, 2 | unchanged: "merge: no gap clear" |
| 166 | StaticCutIn | 60 | **100** | closeup2 | v1 stood instead (27.6) |
| 4 | ConstructionObstacleTwoWays | 28.8 | **100** | closeup2 | 28.8 on closeup1: probably run-to-run variation, not the change |
| 36 | AccidentTwoWays | 33.1 | 37.0 | closeup2 | still stuck on the peek |
| 152 | HardBreakRoute | 60 | 60 | closeup1 | still a vehicle collision |

**12 sweep failures now pass** (17, 48, 89, 90, 57, 18, 214, 216, 62, 200, 166, 4). If nothing else moved, that is about
**+680 points, driving score 81.4 → ~84.5 and success 147 → 159 (72.3 %)** over the 220. These are single runs, so
the estimate is uncertain (route 4 went 28.8 → 100 between two runs of nearly the same code).

**Checks on routes that passed: no regressions** on the default code: 10, 208, 13, 9 (waitline1); 54, 113, 122
(vru1); 1, 6, 20, 25, 79 (closeup1/2); 29 (waitline2). Route 10, the regression route, passes. Route 29's first run
(waitline1) has no result because CARLA segfaulted loading the world (`Signal 11` before the route started); the rerun
(waitline2) passes.

### By scenario type, updated

Superseded by the table in the 27-28 Nov update below, which includes these runs.

### `ASSUME_UNSEEN=0` trial (B, not the default)

Run alone on 25 Nov 17:00, before the other three changes existed (`unseen.log`):

| | Routes |
|---|---|
| Now pass | 38 (33.7), 176 (35.6), 5 (28.6) |
| Further but still stuck on "blocker: oncoming traffic" | 177 (28.4 → 76.4), 172 (41 → 55.2), 178 (44 → 50), 70 (33.9 → 38.4) |
| Unchanged | 174 (33.8) |
| **Worse** | 36 and 4 now **collide** (39.1, 57.1 layout); **6 regresses 100 → 36.1** (stuck on oncoming traffic) |

Turning the assumption off helps only part of the time, and it costs collisions and a regression, so it stays on. Most
of these routes still stand on "blocker: oncoming traffic" with the unseen car not assumed, so the oncoming check
itself (`oncoming_gap`, how the seen cars are judged) is the next thing for B, not the sight assumption.

### What to fix next, revised

1. **Commit the three changes** (bike/pedestrian, plain-box wait point, close-up v2); the regression checks pass.
2. **(Done 27-28 Nov, below.) Forced commits (A), 8 collisions not yet retested**: 14, 43, 44, 47, 106, 162, 189, 194 (of the 10, 48 and 62
   now pass). The commitment still fires where the car's own front is in a crosser's path (furthest clear point =
   its front).
3. **(Done 27-28 Nov, below.) Lights where the car stands (182: 0.0, 59: 5.6, 114: 5.4)**: something in the lane at the light is taken as a
   blocker to go round. Not touched yet.
4. **B, the oncoming check from the peek**: 36, 70, 172, 174, 177, 178, 21, and 38, 176, 5 (which pass with
   `ASSUME_UNSEEN=0`).
5. **Junction waits still left (D)**: 12, 198, 92, 49, and 209/215, which now move but get hit.
6. **Pedestrians in lane following** (145, 146) and the rest of C (88, 152, ...); hang 138, crash 170.

## Update, 27-28 Nov: lights and forced commits (items 2 and 3 above)

One run per route on each code version; logs in `results/pdmgap/r<route>_{base27,fix27,fix27b}`.

### Causes found

- **59, 182 (light, standing):** waiting at a red light, the merge logic backed the car up toward the car queued
  behind it. That car, still long enough to count as parked and within 3 m of the ego's rear, became a "blocker
  until passed", and the overtake logic waited for a clear left lane for good. Then, with that fixed, both start at
  lights red for ~46 s and our own watchdog (30 s at rest) ended them; Bench2Drive's own blocked test allows longer.
- **114 (green light, standing):** each plan from rest at green was a gentle start (0.08 m/s at 1 s, 1.06 at 2 s);
  the agent read that as "planned at rest" and held the brake, so every next plan started from rest again.
- **43, 44, 194 (firetruck running the junction at ~17 m/s, seen late):** the crossing logic decided "can't stop
  short, keep going" by a hair (43: "stops 9.1 m on, clear to 8.6 m on") on the plans' braking limit, 4.6 m/s²; the
  car brakes at ~7.7.

### Changes

| Change | Where |
|---|---|
| A still car wholly behind the ego and in line with it is not a blocker | `classify.cpp` |
| No merge back-up at a red or amber light before the entry | `merge.cpp` |
| "Planned at rest" also needs the plan under 0.5 m/s at 2 s | agent |
| Committed to a crossing only when even a hard stop (7 m/s² after 0.2 s; no lag once braking) cannot stop short; where only a hard stop does, `Decision::emergency_stop` and the agent brakes in full | `crossing.cpp`, `shared_param.hpp` (`cross_hard_decel`, `cross_hard_lag`), planner, bindings, agent |
| Watchdog: waiting at a red light does not count as at rest | `scripts/b2d_evaluator.py` |

### Results

| Route | Type | Sweep | Baseline (27 Nov) | Fixed |
|---|---|---|---|---|
| 182 | VanillaSignalizedTurnEncounterGreenLight | 0.0 | 0.0 | **100** |
| 59 | VanillaSignalizedTurnEncounterRedLight | 5.6 | 5.6 | **70.0** (red light: green lasted 1.6 s as it crossed) |
| 114 | VanillaSignalizedTurnEncounterGreenLight | 5.4 | no result (CARLA) | **100**, then 5.4 (SimLingo asked to stop through a 10 s green, fog) |
| 43 | OppositeVehicleRunningRedLight | 41.4 | 35.5 | **100** (twice) |
| 44 | OppositeVehicleRunningRedLight | 60.0 | 17.6 | 33.8, then **100** with the no-lag fix |
| 194 | OppositeVehicleRunningRedLight | 51.7 | 86.1 | 30.6, 86.1 (firetruck seen too late even for a hard stop) |
| 14 | OppositeVehicleTakingPriority | 60.0 | 36.0 | 60.0, 60.0 |
| 47 | OppositeVehicleTakingPriority | 15.6 | 33.7 | 20.2, 33.7 |
| 106, 162, 189 | | 60.0, 36.0, 16.0 | 23.9, 36.0, 94.9 | 23.9, 60.0, 19.5 (not addressed) |

No regressions: 1, 6, 10, 18, 48, 62, 89 at 100 in both passes; 9, 13, 20 at 100 (first pass); 29 85.5 (outside
lanes, as in earlier runs); 103 60 (in the failing list already). 4 (27.3) and 208 (51.5) failed in the first pass;
both fail often in earlier test runs (4: 7 of 8, 208: 3 of 7) and the hard stop never fired on them. The hard stop
fired on 43, 44, 47, 48, 89.

### Left from these sets

- **106, 189:** the choice flips between `cross` and `merge` every plan or two while the car rolls into the junction
  at ~5 m/s; by the time a commit is forced the stop would be in the path anyway.
- **162:** a merge tangle past the accident.
- **47, 194:** the firetruck is seen too late for any stop.
- **114:** SimLingo's stop flag at green (fog).

### Estimate over the 220

Each rerun route's latest run (49 routes, 26-28 Nov, default code) in place of its sweep result:
**81.4 → 85.3, 147 → 159 pass (72.3 %)**. New passes since the 26 Nov estimate: 182, 43, 44. The rule also takes
the latest single runs that fell: 4 (100 → 27.3), 208 (sweep 100 → 51.5), 29 (100 → 85.5) and 106 (60 → 23.9, the
same before the changes, on the 27 Nov baseline), which together cost about 0.8 points. With those four at their
better runs the estimate would be about 86.1 and 162 pass. Regenerate: `python3 scenario_sweep_220/tools/bytype_update.py`.

### By scenario type, updated to 28 Nov

Superseded by the table in the lane-following update below (same method, later runs).

### What to fix next, revised 28 Nov

1. **Commit the 26-28 Nov changes**; the regression checks pass.
2. **B, the oncoming check from the peek (11 routes)**: 36, 70, 172, 174, 177, 178, 21, and 38, 176, 5 (which pass with
   `ASSUME_UNSEEN=0`). The largest group left; all two-way overtake types sit at 49-59.
3. **Cross/merge flip at junctions**: 106, 189 (and 103, 107 in SignalizedJunctionLeftTurn, now the
   second-worst type at 61.5). Hold the choice once rolling into the junction.
4. **Junction waits (D)**: 12, 198, 92, 49, 209, 215, and 208 (fell once in these runs).
5. **Pedestrians in lane following** (145, 146) and the rest of C (88, 152, ...); 14, 47 (priority vehicle seen
   late); hang 138, crash 170.

## Update, 28 Nov (b): collisions in lane following (C)

Cause group C below: vehicles 31, 69, 87, 99, 111, 121, 140, 152, 164, 173, 180, 188 and pedestrians 145, 146, 151.

### Causes found

- **69 (YieldToEmergencyVehicle):** after merging over for the ambulance the car kept the merge's 1 m spacing and no
  time gap; SimLingo's speed took it to 2 m behind the car ahead at 9 m/s, which then slowed.
- **121, 140, 164 (lane changes), 152, 188 (HardBreakRoute):** the merge or the way round had given up waiting (base
  hopeless), and the only plan left ran 1-5 m into a car alongside, or into a car stopped 3.7 m ahead; it was driven.
- **140 (HighwayExit):** SimLingo's line moved into the left lane with a car alongside there for 2 s, and even base,
  driven along that line, ran 1.0-1.4 m into it.
- **173, 180 (bikes), 145, 146, 151 (pedestrians):** first seen alongside the car or 2 m from its centre: the
  visibility rays went to the actor's box only, which low walls, parked cars and the bike's own frame hide.

### Changes

1. **Yielding to an emergency vehicle ignores SimLingo** (`simlingo_nmpc_agent.py`): no SimLingo speed, stop flag or
   lane-change request while moving over; the planner drives at the limit within the rules and actors.
2. **The merge spacing only while still entering** (`merge.cpp`): `merge_lead_gap` with no time gap until the front
   passes the entry gate, then the lane's own headway.
3. **Waiting weighed again** (`planner.cpp`, `slack_contact` 0.5 m, `slack_wait` 0.3 m): a plan chosen though it runs
   more than 0.5 m into the corridor or the movers, with base hopeless, gives way to base if base is clean (corridor,
   movers and ahead all within 0.3 m). A first version took base whenever it ran into less; it braked mid-merge on 1
   and 120 (0.4-0.9 m into the same car alongside either way, or 4-7 m past the merge entry) and those were hit.
4. **The lane change called off** (`planner.cpp`, `hold_lane` 1.5 s): SimLingo's line asks to change lane and base,
   driven along it, runs into something beyond `slack_contact`: the lane's own path for 1.5 s, then the merge is judged
   again. Not with blockers ahead (route 31 stood for 30 s with it: the path flipped and the way round restarted).
5. **Bikes and pedestrians seen by the rider's body and head** (`actors.py`): rays to 1.0, 1.5 and 1.7 m too.

Offline: `urban_scenarios` the same 12 failures as before; 72 Python tests pass.

### Results

Scores per run, in order (scripts `results/pdmgap/run_lf28*.sh`, logs `results/pdmgap/lf28*.log`). The first run had change 3's first version
and not 4; the later runs have the final forms, and the last of 31, 140, 152, 164 and 188 also the blocker exception:

| Route | Sweep | 28 Nov runs |
|---|---|---|
| 69, 99, 145, 146, 151, 173 | 36-60 | 100 |
| 180, 152 | 36, 60 | 100, 100 (152: 100 x3) |
| 140 | 60 | 60 (before 4), 100, 100 |
| 121 | 60 | 60, 60, 100, 100 |
| 188 | 60 | 100, 100, 36 |
| 164 | 36 | 84.5 (stood), 100, 60 |
| 31 | 65 | 100, 65, 33.4 (stood, the hold: fixed), 100, 100, 39 |
| 87, 111 | 60 | 60 (junction cases, not lane following) |
| 1, 117, 120 (passed) | 100 | 1: 20.9, 27.3, 100, 100; 117: 100, 36, 100, 100; 120: 38.6 (first change 3), 100 |
| 2, 8, 10, 22, 54, 63, 66, 67, 68, 71, 79, 113, 122, 123, 129, 149, 158, 167, 171, 179 | 100 | 100 |

What is left on 31, 164, 188: the traffic sets up a spot where neither waiting nor going is clean (188: the car
ahead braked hard with ours half way into the next lane, both 0.6 m into it). 1 stood once behind a stream it
merges into (merge candidates waiting 7 s for their gap), before the fallback fired.

### Estimate over the 220

Each rerun route's latest run in place of its sweep result: **81.4 → 87.2, 147 → 169 pass (76.8 %)**. Averaging the
28 Nov repeats instead: 87.2, 168.4 (76.6 %). Regenerate: `python3 scenario_sweep_220/tools/bytype_update.py`.

### By scenario type, updated 28 Nov (b)

| Type | Sweep 25 Nov | Now | Passed (sweep → now) | PDM-Lite | PDM passed | Still failing | Changed by the test runs (26-28 Nov) |
|---|---|---|---|---|---|---|---|
| AccidentTwoWays | 48.4 | **49.1** (+0.8) | 1/5 → 1/5 | 100.0 | 5/5 | 36, 70, 172, 174 | 36: 33.1→37 |
| ConstructionObstacleTwoWays | 58.7 | **58.4** (-0.3) | 2/5 → 2/5 | 100.0 | 5/5 | 4, 5, 170 | 4: 28.8→27.3 |
| ParkedObstacleTwoWays | 59.5 | 59.5 | 2/5 → 2/5 | 93.3 | 4/5 | 38, 176, 177 |  |
| SignalizedJunctionLeftTurn | 68.8 | **61.5** (-7.2) | 2/5 → 2/5 | 94.0 | 4/5 | 103, 106, 107 | 106: 60→23.9 |
| NonSignalizedJunctionLeftTurnEnterFlow | 47.4 | **64.1** (+16.7) | 1/5 → 2/5 | 100.0 | 5/5 | 208, 209, 215 | 208: 100→51.5; 209: 30.9→33.7; 214: 21.2→100; 215: 24.9→35.5; 216: 60→100 |
| BlockedIntersection | 55.6 | **66.1** (+10.5) | 2/5 → 3/5 | 100.0 | 5/5 | 21, 49 | 200: 47.6→100 |
| ConstructionObstacle | 72.4 | **67.2** (-5.2) | 2/5 → 2/5 | 100.0 | 5/5 | 31, 155, 161 | 31: 65→39 |
| OppositeVehicleTakingPriority | 67.1 | **70.7** (+3.6) | 2/5 → 2/5 | 92.0 | 4/5 | 14, 47, 87 | 47: 15.6→33.7 |
| NonSignalizedJunctionLeftTurn | 69.4 | **71.5** (+2.0) | 3/5 → 3/5 | 100.0 | 5/5 | 12, 198 | 12: 23.8→34 |
| MergerIntoSlowTrafficV2 | 74.7 | **75.4** (+0.7) | 3/5 → 3/5 | 89.3 | 2/4 | 184, 189 | 189: 16→19.5 |
| EnterActorFlow | 77.3 | 77.3 | 3/5 → 3/5 | 100.0 | 3/3 | 19, 111 |  |
| InterurbanActorFlow | 77.7 | 77.7 | 3/5 → 3/5 | 76.5 | 3/5 | 138, 139 |  |
| DynamicObjectCrossing | 70.0 | **80.0** (+10.0) | 3/5 → 4/5 | 100.0 | 5/5 | 147 | 146: 50→100 |
| VanillaSignalizedTurnEncounterGreenLight | 61.1 | **81.1** (+20.0) | 3/5 → 4/5 | 100.0 | 5/5 | 114 | 182: 0→100 |
| VanillaSignalizedTurnEncounterRedLight | 61.1 | **82.0** (+20.9) | 1/5 → 2/5 | 82.0 | 2/5 | 59, 97, 98 | 59: 5.6→70; 99: 60→100 |
| NonSignalizedJunctionRightTurn | 84.1 | 84.1 | 4/5 → 4/5 | 100.0 | 5/5 | 85 |  |
| VehicleTurningRoutePedestrian | 69.4 | **84.4** (+15.0) | 3/5 → 4/5 | 100.0 | 4/4 | 92 | 18: 25→100 |
| HardBreakRoute | 84.0 | **87.2** (+3.2) | 3/5 → 4/5 | 100.0 | 5/5 | 188 | 152: 60→100; 188: 60→36 |
| VehicleOpensDoorTwoWays | 88.8 | 88.8 | 4/5 → 4/5 | 88.0 | 3/5 | 178 |  |
| T_Junction | 89.0 | 89.0 | 4/5 → 4/5 | 100.0 | 4/4 | 206 |  |
| Accident | 87.2 | **92.0** (+4.8) | 4/5 → 4/5 | 100.0 | 4/4 | 162 | 162: 36→60 |
| HazardAtSideLane | 87.2 | **92.0** (+4.8) | 4/5 → 4/5 | 100.0 | 5/5 | 164 | 164: 36→60 |
| VehicleTurningRoute | 54.6 | **92.0** (+37.4) | 0/5 → 4/5 | 100.0 | 5/5 | 88 | 17: 60→100; 48: 60→100; 88: 32.9→60; 89: 60→100; 90: 60→100 |
| HighwayExit | 87.2 | **95.2** (+8.0) | 3/5 → 4/5 | 100.0 | 5/5 | 128 | 140: 60→100 |
| VanillaNonSignalizedTurnEncounterStopsign | 92.0 | **97.1** (+5.1) | 4/5 → 4/5 | 100.0 | 5/5 | 29 | 29: 100→85.5; 62: 60→100 |
| OppositeVehicleRunningRedLight | 70.6 | **97.2** (+26.6) | 2/5 → 4/5 | 100.0 | 5/5 | 194 | 43: 41.4→100; 44: 60→100; 194: 51.7→86.1 |
| ParkingExit | 99.0 | 99.0 | 4/5 → 4/5 | 100.0 | 5/5 | 78 |  |
| InterurbanAdvancedActorFlow | 99.3 | 99.3 | 4/5 → 4/5 | 100.0 | 5/5 | 141 |  |
| MergerIntoSlowTraffic | 99.7 | 99.7 | 4/5 → 4/5 | 100.0 | 4/4 | 94 |  |
| ControlLoss | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| CrossingBicycleFlow | 87.8 | **100.0** (+12.2) | 4/5 → 5/5 | 100.0 | 5/5 | — | 57: 39.2→100 |
| HazardAtSideLaneTwoWays | 79.2 | **100.0** (+20.8) | 3/5 → 5/5 | 100.0 | 5/5 | — | 173: 60→100; 180: 36→100 |
| HighwayCutIn | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 4/4 | — |  |
| InvadingTurn | 100.0 | 100.0 | 5/5 → 5/5 | 77.5 | 3/4 | — |  |
| ParkedObstacle | 100.0 | 100.0 | 5/5 → 5/5 | 92.0 | 4/5 | — |  |
| ParkingCrossingPedestrian | 78.7 | **100.0** (+21.3) | 3/5 → 5/5 | 100.0 | 5/5 | — | 145: 50→100; 151: 43.7→100 |
| ParkingCutIn | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| PedestrianCrossing | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| SequentialLaneChange | 92.0 | **100.0** (+8.0) | 4/5 → 5/5 | 100.0 | 5/5 | — | 121: 60→100 |
| SignalizedJunctionLeftTurnEnterFlow | 100.0 | 100.0 | 5/5 → 5/5 | 92.0 | 4/5 | — |  |
| SignalizedJunctionRightTurn | 100.0 | 100.0 | 5/5 → 5/5 | 92.0 | 4/5 | — |  |
| StaticCutIn | 92.0 | **100.0** (+8.0) | 4/5 → 5/5 | 100.0 | 5/5 | — | 166: 60→100 |
| VanillaNonSignalizedTurn | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| YieldToEmergencyVehicle | 92.0 | **100.0** (+8.0) | 4/5 → 5/5 | 100.0 | 5/5 | — | 69: 60→100 |
[(1, 100.0, 'lf28c5'), (2, 100.0, 'lf28b'), (4, 27.3, 'fix27'), (6, 100.0, 'fix27b'), (8, 100.0, 'lf28'), (9, 100.0, 'fix27'), (10, 100.0, 'lf28b'), (12, 34.0, 'waitline1'), (13, 100.0, 'fix27'), (14, 60.0, 'fix27b'), (17, 100.0, 'vru1'), (18, 100.0, 'fix27b'), (20, 100.0, 'fix27'), (21, 30.5, 'closeup2'), (22, 100.0, 'lf28'), (25, 100.0, 'closeup2'), (29, 85.5, 'fix27'), (31, 39.0, 'lf28d6'), (36, 37.0, 'closeup2'), (43, 100.0, 'fix27b'), (44, 100.0, 'fix27b'), (47, 33.7, 'fix27b'), (48, 100.0, 'fix27b'), (49, 0.0, 'closeup2'), (54, 100.0, 'lf28b'), (57, 100.0, 'vru1'), (59, 70.0, 'fix27b'), (62, 100.0, 'fix27b'), (63, 100.0, 'lf28'), (66, 100.0, 'lf28'), (67, 100.0, 'lf28'), (68, 100.0, 'lf28'), (69, 100.0, 'lf28b'), (71, 100.0, 'lf28'), (79, 100.0, 'lf28'), (87, 60.0, 'lf28'), (88, 60.0, 'vru1'), (89, 100.0, 'fix27b'), (90, 100.0, 'vru1'), (92, 21.9, 'vru1'), (99, 100.0, 'lf28'), (103, 60.0, 'fix27b'), (106, 23.9, 'fix27'), (111, 60.0, 'lf28'), (113, 100.0, 'lf28'), (114, 5.4, 'fix27b'), (117, 100.0, 'lf28c6'), (120, 100.0, 'lf28b'), (121, 100.0, 'lf28c8'), (122, 100.0, 'lf28'), (123, 100.0, 'lf28'), (129, 100.0, 'lf28'), (140, 100.0, 'lf28d2'), (145, 100.0, 'lf28'), (146, 100.0, 'lf28'), (149, 100.0, 'lf28'), (151, 100.0, 'lf28'), (152, 100.0, 'lf28d4'), (158, 100.0, 'lf28'), (162, 60.0, 'fix27'), (164, 60.0, 'lf28d3'), (166, 100.0, 'closeup2'), (167, 100.0, 'lf28b'), (171, 100.0, 'lf28b'), (173, 100.0, 'lf28'), (179, 100.0, 'lf28'), (180, 100.0, 'lf28b'), (182, 100.0, 'fix27b'), (188, 36.0, 'lf28d5'), (189, 19.5, 'fix27'), (194, 86.1, 'fix27b'), (198, 23.4, 'waitline1'), (200, 100.0, 'closeup2'), (208, 51.5, 'fix27'), (209, 33.7, 'waitline1'), (214, 100.0, 'waitline1'), (215, 35.5, 'waitline1'), (216, 100.0, 'waitline1')]

### What to fix next, revised 28 Nov (b)

1. **B, the oncoming check from the peek (11 routes)**: 36, 70, 172, 174, 177, 178, 21, and 38, 176, 5. All two-way
   overtake types are still the worst.
2. **Cross/merge flip at junctions**: 106, 189, 103, 107; and 87, 111 (cars across the path at junctions).
3. **Junction waits (D)**: 12, 198, 92, 49, 209, 215, 208.
4. **Lane following left**: 31, 164, 188 (no clean choice, varies by run); merges that stand behind a stream (1).

## By scenario type

Sorted worst first. PDM-Lite's score is over the routes it has a result for.

| Type | Ours | Passed | PDM-Lite | PDM passed | Failed routes |
|---|---|---|---|---|---|
| NonSignalizedJunctionLeftTurnEnterFlow | 47.4 | 1/5 | 100.0 | 5/5 | 209, 214, 215, 216 |
| AccidentTwoWays | 48.4 | 1/5 | 100.0 | 5/5 | 36, 70, 172, 174 |
| VehicleTurningRoute | 54.6 | 0/5 | 100.0 | 5/5 | 17, 48, 88, 89, 90 |
| BlockedIntersection | 55.6 | 2/5 | 100.0 | 5/5 | 21, 49, 200 |
| ConstructionObstacleTwoWays | 58.7 | 2/5 | 100.0 | 5/5 | 4, 5, 170 |
| ParkedObstacleTwoWays | 59.5 | 2/5 | 93.3 | 4/5 | 38, 176, 177 |
| VanillaSignalizedTurnEncounterGreenLight | 61.1 | 3/5 | 100.0 | 5/5 | 114, 182 |
| VanillaSignalizedTurnEncounterRedLight | 61.1 | 1/5 | 82.0 | 2/5 | 59, 97, 98, 99 |
| OppositeVehicleTakingPriority | 67.1 | 2/5 | 92.0 | 4/5 | 14, 47, 87 |
| SignalizedJunctionLeftTurn | 68.8 | 2/5 | 94.0 | 4/5 | 103, 106, 107 |
| VehicleTurningRoutePedestrian | 69.4 | 3/5 | 100.0 | 4/4 | 18, 92 |
| NonSignalizedJunctionLeftTurn | 69.4 | 3/5 | 100.0 | 5/5 | 12, 198 |
| DynamicObjectCrossing | 70.0 | 3/5 | 100.0 | 5/5 | 146, 147 |
| OppositeVehicleRunningRedLight | 70.6 | 2/5 | 100.0 | 5/5 | 43, 44, 194 |
| ConstructionObstacle | 72.4 | 2/5 | 100.0 | 5/5 | 31, 155, 161 |
| MergerIntoSlowTrafficV2 | 74.7 | 3/5 | 89.3 | 2/4 | 184, 189 |
| EnterActorFlow | 77.3 | 3/5 | 100.0 | 3/3 | 19, 111 |
| InterurbanActorFlow | 77.7 | 3/5 | 76.5 | 3/5 | 138, 139 |
| ParkingCrossingPedestrian | 78.7 | 3/5 | 100.0 | 5/5 | 145, 151 |
| HazardAtSideLaneTwoWays | 79.2 | 3/5 | 100.0 | 5/5 | 173, 180 |
| HardBreakRoute | 84.0 | 3/5 | 100.0 | 5/5 | 152, 188 |
| NonSignalizedJunctionRightTurn | 84.1 | 4/5 | 100.0 | 5/5 | 85 |
| Accident | 87.2 | 4/5 | 100.0 | 4/4 | 162 |
| HazardAtSideLane | 87.2 | 4/5 | 100.0 | 5/5 | 164 |
| HighwayExit | 87.2 | 3/5 | 100.0 | 5/5 | 128, 140 |
| CrossingBicycleFlow | 87.8 | 4/5 | 100.0 | 5/5 | 57 |
| VehicleOpensDoorTwoWays | 88.8 | 4/5 | 88.0 | 3/5 | 178 |
| T_Junction | 89.0 | 4/5 | 100.0 | 4/4 | 206 |
| SequentialLaneChange | 92.0 | 4/5 | 100.0 | 5/5 | 121 |
| StaticCutIn | 92.0 | 4/5 | 100.0 | 5/5 | 166 |
| VanillaNonSignalizedTurnEncounterStopsign | 92.0 | 4/5 | 100.0 | 5/5 | 62 |
| YieldToEmergencyVehicle | 92.0 | 4/5 | 100.0 | 5/5 | 69 |
| ParkingExit | 99.0 | 4/5 | 100.0 | 5/5 | 78 |
| InterurbanAdvancedActorFlow | 99.3 | 4/5 | 100.0 | 5/5 | 141 |
| MergerIntoSlowTraffic | 99.7 | 4/5 | 100.0 | 4/4 | 94 |
| ControlLoss | 100.0 | 5/5 | 100.0 | 5/5 | — |
| HighwayCutIn | 100.0 | 5/5 | 100.0 | 4/4 | — |
| InvadingTurn | 100.0 | 5/5 | 77.5 | 3/4 | — |
| ParkedObstacle | 100.0 | 5/5 | 92.0 | 4/5 | — |
| ParkingCutIn | 100.0 | 5/5 | 100.0 | 5/5 | — |
| PedestrianCrossing | 100.0 | 5/5 | 100.0 | 5/5 | — |
| SignalizedJunctionLeftTurnEnterFlow | 100.0 | 5/5 | 92.0 | 4/5 | — |
| SignalizedJunctionRightTurn | 100.0 | 5/5 | 92.0 | 4/5 | — |
| VanillaNonSignalizedTurn | 100.0 | 5/5 | 100.0 | 5/5 | — |

## The 73 failures by cause

From `causes.json` (`tools/classify.py`): for a collision, the plan chosen in the 2 s before the impact and whether a
commitment was forced; for a route ended at rest, what the planner's notes said while the car stood.

### A. Junction gap decisions: 20 collisions

Routes 14, 18, 43, 44, 47, 48, 57, 62, 85, 88, 90, 103, 106, 107, 161, 162, 184, 189, 194, 216.

The plan before the impact was `cross` or `merge`, and in **11 of them a commitment was forced** ("no stopping short
of their path now, going on": 14, 43, 44, 47, 48, 62, 106, 162, 189, 194, and 184's merge). The 24 Nov fix made the
commitment need the car to be unable to stop by the furthest clear wait point. But where the spot the car stands on is
itself in a crosser's predicted path, that point is the car's own front, and the commitment still fires at walking
pace (route 10 on 24 Nov, "clear to 0.0 m on"). Behind that is the gap judged on 2 s only, while the crossing is
3 s or more off from a crawl (route 103). Judging until the car is through (tried 25 Nov) left 103 waiting for good:
the stream never offers such a gap. Includes the OppositeVehicle types (43, 44, 47, 194, 14), where a priority vehicle
launches when the car reaches the junction (route 14: the fire truck classed parked while it waits).

### B. Waiting for good to overtake against oncoming traffic: 14

Routes 4, 5, 21, 36, 38, 59, 70, 172, 174, 176, 177, 178, 182, 200.

Every one stood on "blocker: oncoming traffic, waiting" and "peek: edged out to see down the left lane" (todo 22).
The way round is not even offered (route 36: 0 of 163 plans standing; 172: 6 of 239), so the 25 Nov corridor change
is not involved; it stops at the oncoming-traffic check. All two-way overtake types are hit: AccidentTwoWays 4/5,
ParkedObstacleTwoWays 3/5, ConstructionObstacleTwoWays 2/5. PDM-Lite passes 19 of these 20 routes. 59 and 182 are
light routes where something in the lane ahead was taken for a blocker; 21 and 200 are BlockedIntersection.

### C. Collisions in plain lane following: 15 (vehicles) + 3 (pedestrians)

Vehicles: 17, 31, 69, 87, 89, 99, 111, 121, 140, 152, 164, 166, 173, 180, 188. Pedestrians: 145, 146, 151.

The plan was `base` (or `borrow_left` on 152) or the impact could not be placed (17, 69, 89, 140, 151, 173, 180:
no sudden speed change in the log). Mixed: cut-ins and hard brakes ahead (166, 152, 188), cars turning across
(VehicleTurningRoute 0/5: 17, 88, 89, 90 also in A), a pedestrian from behind a parked car (145, 146, 151, as route 63
did on 15 Nov). These need looking at one by one.

### D. Waiting for good at a junction: 10

Routes 12, 19, 49, 92, 114, 198, 206, 209, 214, 215.

Standing on "cross: clear, from 4-6 s" (the gap is always the next car's) or "merge: no gap clear": EnterActorFlow
and NonSignalizedJunctionLeftTurnEnterFlow (4 of 5 failed). The other side of A: judged stricter, the car waits for
good; judged looser, it is hit. Route 114 is different: stopped short of the light it starts at, it stood from
15 s to 27 s with no gate, SimLingo not asking to stop and nothing nearer than 73 m. To look at.

### E. Rules and route: 7

- Red light: 97, 98 (PDM-Lite also runs these two: 70 each).
- Outside the route's lanes: 78, 139, 141 (scores 88-97).
- Deviated from the route: 94, 128.

### F. Other: 4

- SimLingo asking to stop, nothing else holding the car: 147 (0.0), 155.
- Hang: 138 (no result, cut off at 10 min).
- Agent crashed: 170.

## What to fix next, by routes at stake

(As written on 25 Nov; see "What to fix next, revised" in the 26 Nov update above.)

1. **Overtaking against oncoming traffic (B, 14 routes, PDM-Lite passes 19 of 20 of these types):** the check that
   oncoming traffic is clear never passes from the peek position. todo 22's options: creep forward while sight does not
   improve, judge the unseen car at the flow's speed rather than the limit, or a smaller `oncoming_gap` from rest.
2. **Junction gap decisions (A + D, 30 routes):** one policy for when to go and when to commit, tried against both
   failure modes at once (collisions on 103, 106, 107, 10; waiting on 19, 209, 214, 215). A wider window alone traded
   one for the other.
3. **Lane-following collisions (C, 18):** go through them one by one; the pedestrian ones overlap with route 63's
   braking (braking at the limit for a pedestrian even when a full stop is not possible).
4. **Route 114 standing still at a green light**, the hang (138) and the crash (170).

## Caveats

- One run per route; the 44-route results move by several routes between runs with no code change.
- The watchdog (30 s at rest, 70 s in all) ended 34 routes; PDM-Lite ran with Bench2Drive's own limits.
- PDM-Lite's numbers are its own single run on another machine (`../../bench2drive_PDM_Results/pdm_lite`).

## Files

- `runs.json`: every route's result; `causes.json`: each failure's cause, impact time, notes
- `runs/<route>_<Type>/`: leaderboard result, logs, planner logs; `runs/<name>.log`: runner output
- `videos/<route>_<Type>.mp4`: all 220
- `sweep.log`, `routes.txt`, `run_all.sh`, `run_one.sh`, `tools/`: how it ran
- `commit.txt`, `working_tree.diff`: the code that ran
