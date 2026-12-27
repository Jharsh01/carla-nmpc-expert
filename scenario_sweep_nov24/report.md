# Scenario sweep, 24 Nov 2026: simlingo_nmpc on all 44 Bench2Drive types

Run 24 Nov 2026, 14:36–16:12, on `a65d129` plus the uncommitted working tree (the 22 Nov route 114/18 fixes and
junction changes 1-3 of `docs/improvements_vs_pdm.md`; exact diff in `working_tree.diff`). One route per type: the
39 routes of the 15 Nov sweep (`../scenario_sweep/report.md`) plus, for the first time, one route of each of the five
highway/yield types (66, 22, 135, 128, 117). Same settings as 15 Nov:

```
scripts/run_bench2drive.sh --agent simlingo_nmpc --routes <r> --tries 1 --no-cot --fast --video   # watchdog 30 s at rest / 70 s total, 10 min cap
```

Rerun: `bash scenario_sweep_nov24/run_all.sh` (skips routes that already have a result); `python3 tools/collect.py` rebuilds `runs.json`.

## Summary

- **31 of 44 pass** (100, no infractions). Mean driving score **84.8**.
- On the 39 routes of 15 Nov: mean **85.5** (was 82.2), 28 pass (was 28). Same count, different routes.
- Against PDM-Lite on the 40 routes it has a result for: **85.1 vs 98.2**; 28 vs 38 pass. Ours beats it only on 210.
- No hangs this time (route 136 hung on 15 Nov).
- **One root cause covers 6 of the 13 failures**: the cross/merge gap decision (routes 103, 10, 18, 14, 117, 128). Fixing it is worth far more than anything else.

| | 15 Nov | 24 Nov |
|---|---|---|
| Fixed since | — | 39 (36→100), 114 (0→100), 210 (29.9→100), 103 (28.6→60), 14 (22.5→60) |
| Newly broken | — | **10 (100→60), 208 (100→49.9), 18 (80→25)** |
| Unchanged failures | — | 19 (26.7), 63 (50), 80 (14.4), 136 (57→56), 73 (60→34) |
| New types | — | 22 ✅, 135 ✅, 66 (70), 128 (71.6), 117 (53.8) |

## All 44 routes

| Route | Type | PDM-Lite | 15 Nov | **24 Nov** | Infractions / end |
|---|---|---|---|---|---|
| 1 | ParkedObstacle | 100 | 100 | ✅ 100 | |
| 37 | ParkedObstacleTwoWays | 100 | 100 | ✅ 100 | |
| 30 | ConstructionObstacle | 100 | 100 | ✅ 100 | |
| 4 | ConstructionObstacleTwoWays | 100 | 100 | ✅ 100 | |
| 32 | Accident | – | 100 | ✅ 100 | |
| 6 | AccidentTwoWays | 100 | 100 | ✅ 100 | |
| 2 | HazardAtSideLane | 100 | 100 | ✅ 100 | |
| 71 | HazardAtSideLaneTwoWays | 100 | 100 | ✅ 100 | |
| 73 | VehicleOpensDoorTwoWays | 100 | 60 | ❌ **33.9** | stuck behind the car with the open door (watchdog) |
| 20 | BlockedIntersection | 100 | 100 | ✅ 100 | |
| 41 | InvadingTurn | – | 100 | ✅ 100 | |
| 0 | ParkingCutIn | 100 | 100 | ✅ 100 | |
| 39 | StaticCutIn | 100 | 36 | ✅ **100** | |
| 24 | HighwayCutIn | 100 | 100 | ✅ 100 | |
| 79 | HardBreakRoute | 100 | 100 | ✅ 100 | |
| 7 | ParkingExit | 100 | 100 | ✅ 100 | |
| 103 | SignalizedJunctionLeftTurn | 70 | 28.6 | ❌ **60** | collision, vehicle 3891 |
| 10 | NonSignalizedJunctionLeftTurn | 100 | 100 | ❌ **60** | collision, vehicle 3750 |
| 210 | SignalizedJunctionLeftTurnEnterFlow | 60 | 29.9 | ✅ **100** | |
| 208 | NonSignalizedJunctionLeftTurnEnterFlow | 100 | 100 | ❌ **49.9** | stop-go in the junction, out of time (70 s) |
| 8 | SignalizedJunctionRightTurn | 100 | 100 | ✅ 100 | |
| 13 | NonSignalizedJunctionRightTurn | 100 | 100 | ✅ 100 | |
| 136 | InterurbanActorFlow | 100 | 57.2 | ❌ 55.9 | hit the verge on the turn, then stuck |
| 132 | InterurbanAdvancedActorFlow | 100 | 100 | ✅ 100 | |
| 19 | EnterActorFlow | – | 26.7 | ❌ 26.7 | never found a gap (watchdog) |
| 9 | OppositeVehicleRunningRedLight | 100 | 100 | ✅ 100 | |
| 14 | OppositeVehicleTakingPriority | 100 | 22.5 | ❌ **60** | collision, fire truck 3696 |
| 54 | CrossingBicycleFlow | 100 | 100 | ✅ 100 | |
| 122 | DynamicObjectCrossing | 100 | 100 | ✅ 100 | |
| 63 | ParkingCrossingPedestrian | 100 | 50 | ❌ 50 | pedestrian hit |
| 113 | PedestrianCrossing | 100 | 100 | ✅ 100 | |
| 17 | VehicleTurningRoute | 100 | 100 | ✅ 100 | |
| 18 | VehicleTurningRoutePedestrian | 100 | 80 | ❌ **25** | pedestrian hit (stop sign now kept) |
| 25 | VanillaSignalizedTurnEncounterRedLight | 100 | 100 | ✅ 100 | |
| 114 | VanillaSignalizedTurnEncounterGreenLight | 100 | 0 | ✅ **100** | |
| 26 | VanillaNonSignalizedTurn | 100 | 100 | ✅ 100 | |
| 29 | VanillaNonSignalizedTurnEncounterStopsign | 100 | 100 | ✅ 100 | |
| 193 | T_Junction | – | 100 | ✅ 100 | |
| 80 | ControlLoss | 100 | 14.4 | ❌ 14.4 | stopped before the debris (watchdog) |
| 66 | YieldToEmergencyVehicle | 100 | – | ❌ 70 | did not yield to the emergency vehicle |
| 22 | MergerIntoSlowTraffic | 100 | – | ✅ 100 | |
| 135 | MergerIntoSlowTrafficV2 | 100 | – | ✅ 100 | |
| 128 | HighwayExit | 100 | – | ❌ 71.6 | emergency stop mid lane change, then stuck |
| 117 | SequentialLaneChange | 100 | – | ❌ 53.8 | collision, vehicle 3708; 11 m outside route lanes |

PDM-Lite "–": no result in its run (`../../bench2drive_PDM_Results/pdm_lite`). `min_speed_infractions` appear on every
route and are not penalised; left out.

## The failures by cause

Times are simulation seconds, from `runs/<route>_<Type>/viz/bench2drive_<r>/nmpc.jsonl`. Videos in `videos/`.

### A. The gap decision commits to unsafe gaps (6 routes: 103, 10, 18, 14, 117, 128)

The same pattern in the cross and merge candidates (`nmpc/src/constraint/crossing.cpp`):

1. **A gap is accepted ahead of an actor already in the conflict area.** The notes read
   `cross: clear, from 0.0 s, ahead of <id>` while the same plan lists `crosser in the lane from 0.0 s …`.
2. **"No stopping short of their path now, going on" fires at walking pace** (2.4-4.3 m/s), when the car could
   stop within a metre or two, so it commits.
3. **Once committed it accelerates hard** (up to 6-8 m/s²) instead of braking, and is hit by the actor it chose to go
   ahead of.
4. **The target flips every plan or two** (cross:A, base, merge:B, cross:C), so no choice is held.

| Route | What happened |
|---|---|
| 103 | Crept in the junction 6-24 s. 24.35 s: `cross: clear … ahead of 3891` with a crosser in the lane from 0.0 s; "no stopping" at 2.5 m/s; 7.7 m/s² to 9.2 m/s; hit by 3891 at ~26.5 s. |
| 10 | Same. 30.75 s: cross ahead of 3750 at 2.4 m/s, "no stopping" one plan later, 7.6 m/s; braked −11.9 at 32.55 s; hit by 3750. Passed on 15 Nov; 60 on 22 Nov too. Not a fluke. |
| 18 | The stop sign is now kept ("stop sign: held, going on", 18.15 s). Then at 24.35 s, 4.1 m/s: `pass:3697` / `cross ahead of 3697`, a **pedestrian** in the lane from 0.0 s; "no stopping" at 4.3 m/s; 5.9 m/s² to 9 m/s through the pedestrian. The worst case: speeding up into a pedestrian. |
| 14 | 18.95-20.55 s: `merge: clear ahead of 3696` (the fire truck that takes priority, at 16.8 m/s) repeatedly; accelerated to 8 m/s into its path; hit. Same as 15 Nov. |
| 117 | 8.75-15 s: merge target switches 3716→3711→3708→3704→3708→3715→3708 within 6 s, merge speed caps of up to **38.9 m/s**, several failed plans; "no stopping before the entry now, going on"; hit 3708 and 11 m outside the route lanes. |
| 128 | 10.9-12.3 s, at 9-11 m/s merging for the exit: merge/pass/cross switching, most plans failed, same-direction cars in the next lane noted as "crossers … from 0.0 s"; the held plan braked at **−19.8 m/s²** to a stop on the highway. Afterwards SimLingo asks 0-3 m/s from its odd pose; creeps at 0.5 m/s; watchdog. |

**What to change:**
- reject any gap where any actor's occupancy of the conflict area starts at or before now (not only the chosen one);
- commit ("no stopping") only when the stopping distance at the current speed exceeds the distance to the conflict, never under ~5 m/s;
- after a commit, cap acceleration and keep braking available;
- for pedestrians, never "go ahead of";
- hold a chosen cross/merge target for a minimum time;
- check the merge speed cap (38.9 m/s on 117);
- for same-direction traffic in an adjacent lane, use lane-change logic, not a crosser.

Route 10 is the regression test: it passed on 15 Nov.

### B. Stop gates that hold the car although the cross check says go (route 208, new)

208 passed on 15 Nov. Now at rest 54 of 70 s. The most common note at rest is `cross: clear` / `going across`, and
SimLingo asks 5-8 m/s, but the plans' own speed stays at about 0 (sometimes negative). Throttle 1.0
(`a_ref` 10-11) alternates with brake 0.7. Hard gates sit 2-4 m ahead, and at 37 s and 47 s one sits **behind** the car
(−7 m). Suspect the uncommitted `nmpc/src/constraint/stop.cpp` change (a gate behind the car must never bind).
Run 208 on `a65d129` alone to confirm.

### C. Not yet worked on (as expected)

| Route | Cause | Next step (from todo.md) |
|---|---|---|
| 73 | Now treats the parked SUV as a blocker and waits (15 Nov: hit the door). Waited for oncoming traffic; edged out and backed up to look; `borrow_left` never chosen again even after the oncoming notes cleared at ~21 s. Watchdog at 33.9 %. | Door in the footprint; see why borrow is not offered once clear. |
| 80 | Debris as blockers; waits to go round. Identical to 15 Nov. | Drive over objects below ground clearance. |
| 63 | Pedestrian from between parked cars; "cross: no stopping". Identical score. | Brake at the limit for pedestrians; slower past parked rows. Overlaps with A. |
| 19 | No gap in the flow ever accepted. Identical. | PDM-Lite's gap acceptance. Careful: A says our gaps are sometimes too loose; here too tight. |
| 136 | Turned at ~19 s (no long wait this time), steered to −0.86, hit `static.terrain` at 24.1 s (−28.7 m/s²), then stuck with SimLingo asking 0.3 m/s. | Keep the turn path on the lane; recovery after a verge strike. |
| 66 | `yield_emergency_vehicle_infractions` (×0.7). | Yield rule for emergency vehicles. |

## What to fix first

1. **The gap decision (A):** six routes, two of them pedestrian or fire-truck collisions. Use 10, 103, 18 as the
   test set, then 14, 117, 128.
2. **The stop gate behind the car (B):** confirm on `a65d129`; probably a small fix, and 208 passed before.
3. **Then from todo.md:** 63 (overlaps with A), 73, 80, 19, 136, 66.

The regression checks open in todo.md item 3 (routes 0, 1, 4, 6, 8 with changes 1-3) all **pass** here, so
changes 1-3 can be committed **without** the `stop.cpp` change until B is understood.

## Caveats

- One run per route, and runs are not repeatable (route 39 went 36→100 with no change aimed at it; 103 was 100 in
  r103_fresh2 and 60 here). A single pass is not proof.
- The 30 s at-rest watchdog ended 73, 19, 80, 136 and 128. None was waiting at a red light, so the 30 s vs 180 s
  question does not change any result here.
- PDM-Lite's numbers are one run each from its own sweep on another machine.

## Files

- `runs/<route>_<Type>/`: leaderboard result (`res/`), logs (`out/`), planner logs (`viz/`); `runs/<name>.log`: runner output
- `videos/<route>_<Type>.mp4`: all 44
- `runs.json`: all results; `sweep.log`: the batch log; `working_tree.diff`, `commit.txt`: the code that ran
