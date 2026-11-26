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

The sweep's table with each route's latest run on the current default code put in place of its sweep result: test
runs after 25 Nov 18:00, not the `ASSUME_UNSEEN=0` trial. 37 routes were rerun; the other 183 keep their sweep
results. Sorted worst first by the updated score. PDM-Lite's score is over the routes it has a result for.

| Type | Sweep 25 Nov | Now | Passed (sweep → now) | PDM-Lite | PDM passed | Still failing | Changed by the 26 Nov runs |
|---|---|---|---|---|---|---|---|
| AccidentTwoWays | 48.4 | **49.1** (+0.8) | 1/5 → 1/5 | 100.0 | 5/5 | 36, 70, 172, 174 | 36: 33.1→37 |
| ParkedObstacleTwoWays | 59.5 | 59.5 | 2/5 → 2/5 | 93.3 | 4/5 | 38, 176, 177 |  |
| VanillaSignalizedTurnEncounterGreenLight | 61.1 | 61.1 | 3/5 → 3/5 | 100.0 | 5/5 | 114, 182 |  |
| VanillaSignalizedTurnEncounterRedLight | 61.1 | 61.1 | 1/5 → 1/5 | 82.0 | 2/5 | 59, 97, 98, 99 |  |
| BlockedIntersection | 55.6 | **66.1** (+10.5) | 2/5 → 3/5 | 100.0 | 5/5 | 21, 49 | 200: 47.6→100 |
| OppositeVehicleTakingPriority | 67.1 | 67.1 | 2/5 → 2/5 | 92.0 | 4/5 | 14, 47, 87 |  |
| SignalizedJunctionLeftTurn | 68.8 | 68.8 | 2/5 → 2/5 | 94.0 | 4/5 | 103, 106, 107 |  |
| DynamicObjectCrossing | 70.0 | 70.0 | 3/5 → 3/5 | 100.0 | 5/5 | 146, 147 |  |
| OppositeVehicleRunningRedLight | 70.6 | 70.6 | 2/5 → 2/5 | 100.0 | 5/5 | 43, 44, 194 |  |
| NonSignalizedJunctionLeftTurn | 69.4 | **71.5** (+2.0) | 3/5 → 3/5 | 100.0 | 5/5 | 12, 198 | 12: 23.8→34 |
| ConstructionObstacle | 72.4 | 72.4 | 2/5 → 2/5 | 100.0 | 5/5 | 31, 155, 161 |  |
| ConstructionObstacleTwoWays | 58.7 | **72.9** (+14.2) | 2/5 → 3/5 | 100.0 | 5/5 | 5, 170 | 4: 28.8→100 |
| NonSignalizedJunctionLeftTurnEnterFlow | 47.4 | **73.8** (+26.4) | 1/5 → 3/5 | 100.0 | 5/5 | 209, 215 | 209: 30.9→33.7; 214: 21.2→100; 215: 24.9→35.5; 216: 60→100 |
| MergerIntoSlowTrafficV2 | 74.7 | 74.7 | 3/5 → 3/5 | 89.3 | 2/4 | 184, 189 |  |
| EnterActorFlow | 77.3 | 77.3 | 3/5 → 3/5 | 100.0 | 3/3 | 19, 111 |  |
| InterurbanActorFlow | 77.7 | 77.7 | 3/5 → 3/5 | 76.5 | 3/5 | 138, 139 |  |
| ParkingCrossingPedestrian | 78.7 | 78.7 | 3/5 → 3/5 | 100.0 | 5/5 | 145, 151 |  |
| HazardAtSideLaneTwoWays | 79.2 | 79.2 | 3/5 → 3/5 | 100.0 | 5/5 | 173, 180 |  |
| HardBreakRoute | 84.0 | 84.0 | 3/5 → 3/5 | 100.0 | 5/5 | 152, 188 |  |
| NonSignalizedJunctionRightTurn | 84.1 | 84.1 | 4/5 → 4/5 | 100.0 | 5/5 | 85 |  |
| VehicleTurningRoutePedestrian | 69.4 | **84.4** (+15.0) | 3/5 → 4/5 | 100.0 | 4/4 | 92 | 18: 25→100 |
| Accident | 87.2 | 87.2 | 4/5 → 4/5 | 100.0 | 4/4 | 162 |  |
| HazardAtSideLane | 87.2 | 87.2 | 4/5 → 4/5 | 100.0 | 5/5 | 164 |  |
| HighwayExit | 87.2 | 87.2 | 3/5 → 3/5 | 100.0 | 5/5 | 128, 140 |  |
| VehicleOpensDoorTwoWays | 88.8 | 88.8 | 4/5 → 4/5 | 88.0 | 3/5 | 178 |  |
| T_Junction | 89.0 | 89.0 | 4/5 → 4/5 | 100.0 | 4/4 | 206 |  |
| SequentialLaneChange | 92.0 | 92.0 | 4/5 → 4/5 | 100.0 | 5/5 | 121 |  |
| VehicleTurningRoute | 54.6 | **92.0** (+37.4) | 0/5 → 4/5 | 100.0 | 5/5 | 88 | 17: 60→100; 48: 60→100; 88: 32.9→60; 89: 60→100; 90: 60→100 |
| YieldToEmergencyVehicle | 92.0 | 92.0 | 4/5 → 4/5 | 100.0 | 5/5 | 69 |  |
| ParkingExit | 99.0 | 99.0 | 4/5 → 4/5 | 100.0 | 5/5 | 78 |  |
| InterurbanAdvancedActorFlow | 99.3 | 99.3 | 4/5 → 4/5 | 100.0 | 5/5 | 141 |  |
| MergerIntoSlowTraffic | 99.7 | 99.7 | 4/5 → 4/5 | 100.0 | 4/4 | 94 |  |
| ControlLoss | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| CrossingBicycleFlow | 87.8 | **100.0** (+12.2) | 4/5 → 5/5 | 100.0 | 5/5 | — | 57: 39.2→100 |
| HighwayCutIn | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 4/4 | — |  |
| InvadingTurn | 100.0 | 100.0 | 5/5 → 5/5 | 77.5 | 3/4 | — |  |
| ParkedObstacle | 100.0 | 100.0 | 5/5 → 5/5 | 92.0 | 4/5 | — |  |
| ParkingCutIn | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| PedestrianCrossing | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| SignalizedJunctionLeftTurnEnterFlow | 100.0 | 100.0 | 5/5 → 5/5 | 92.0 | 4/5 | — |  |
| SignalizedJunctionRightTurn | 100.0 | 100.0 | 5/5 → 5/5 | 92.0 | 4/5 | — |  |
| StaticCutIn | 92.0 | **100.0** (+8.0) | 4/5 → 5/5 | 100.0 | 5/5 | — | 166: 60→100 |
| VanillaNonSignalizedTurn | 100.0 | 100.0 | 5/5 → 5/5 | 100.0 | 5/5 | — |  |
| VanillaNonSignalizedTurnEncounterStopsign | 92.0 | **100.0** (+8.0) | 4/5 → 5/5 | 100.0 | 5/5 | — | 62: 60→100 |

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
2. **Forced commits (A), 8 collisions not yet retested**: 14, 43, 44, 47, 106, 162, 189, 194 (of the 10, 48 and 62
   now pass). The commitment still fires where the car's own front is in a crosser's path (furthest clear point =
   its front).
3. **Lights where the car stands (182: 0.0, 59: 5.6, 114: 5.4)**: something in the lane at the light is taken as a
   blocker to go round. Not touched yet.
4. **B, the oncoming check from the peek**: 36, 70, 172, 174, 177, 178, 21, and 38, 176, 5 (which pass with
   `ASSUME_UNSEEN=0`).
5. **Junction waits still left (D)**: 12, 198, 92, 49, and 209/215, which now move but get hit.
6. **Pedestrians in lane following** (145, 146) and the rest of C (88, 152, ...); hang 138, crash 170.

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
