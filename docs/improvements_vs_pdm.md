# Closing the gap to PDM-Lite

Tracks the work on the scenarios PDM-Lite passes and SimLingo + NMPC does not (from `scenario_sweep/report.md`,
15 Nov, and PDM-Lite's run in `../bench2drive_PDM_Results/pdm_lite`). Newest entry at the bottom of each section.

Starting point: branch `lane-band-worker-timing` at `a65d129`, plus the uncommitted 22 Nov changes (routes 114
and 18 fixed, see learnings.md).

## Order

1. Junction gap decisions: 103, 210, 14, 19, 136; route 10 regression (60 % on the new machine)
2. Pedestrian braking: 63
3. Obstacle shapes: 73 (open door), 80 (debris)
4. Speed past a stopped queue: 39
5. Yield to emergency vehicles (66), then sweep the highway types

## Status

| Route | Type | PDM-Lite | NMPC (sweep) | NMPC now | Notes |
|---|---|---|---|---|---|
| 10 | NonSignalizedJunctionLeftTurn | 100 | 100 (60 on 22 Nov) | 100 (r10_fresh2) | changes 1-3 |
| 103 | SignalizedJunctionLeftTurn | 70 | 28.6 | 100 (r103_fresh2) | fresh forecast window (change 3) |
| 210 | SignalizedJunctionLeftTurnEnterFlow | 60 | 29.9 | 100 (r210_fresh2) | changes 1-3; no hysteresis change needed |
| 14 | OppositeVehicleTakingPriority | 100 | 22.5 | | |
| 19 | EnterActorFlow | (3/3 other routes) | 26.7 | | |
| 136 | InterurbanActorFlow | 100 | 57.2 | | |
| 63 | ParkingCrossingPedestrian | 100 | 50.0 | | |
| 73 | VehicleOpensDoorTwoWays | 100 | 60.0 | | |
| 80 | ControlLoss | 100 | 14.4 | | |
| 39 | StaticCutIn | 100 | 36.0 | | |
| 66 | YieldToEmergencyVehicle | 100 | 70 | | |

## Change log

### 22 Nov — step 1, junctions

**Baselines (this machine, one run each).** Route 103: 60.0 (completed, `collisions_vehicle`; the sweep had 28.6).
Route 10: 60.0 (collision, 22 Nov `results/bench2drive/r10_base`). Runs go in `results/pdmgap/r<route>_<tag>`.

**What the logs show.**
- Route 103: car 3873, oncoming and going straight (its world heading constant at -0.155 rad), hit us as we turned
  left across its lane. *(First read as the oncoming car turning across us: the scene logs are in the ego's frame,
  and it was our own turn that made it look like it rotated. Corrected after checking world poses.)* The crossing
  check (`cross`, crossing.cpp) had the conflict in view: replayed with a debug note, the judged drive's box
  overlaps 3873's at t ≈ 1.75 s. But once set off across a gap, the forecast window was counted from the set-off
  (`window = max(0.5, 2 - (t - cross_go_t))`): 1.4 s after setting off it was 0.6 s, so 3873, due 1.25-2.5 s on,
  was never judged. At set-off 3873's crossing was over 2 s off and outside the window too.
- Route 10: at 12.15–12.55 s the plan passed *behind* oncoming car 3723 (`cross`, ahead of none), at 12.75 s it
  switched to going *ahead* of it (`cross:3723`) on a gap judged with `cross_buffer` 0 and boxes grown by a fixed
  0.5 m / 0.2 m. At 13.55 s the gap read shut but the car could no longer stop ("no stopping short ... going on"),
  and 3723 hit it at 14.0 s.

**Changes.**
1. `middle_layer/perception/sensors/actors.py`: tracker yaw rate (`Track.yaw_rate`, fit over 0.5 s of headings). A
   vehicle turning at over 0.1 rad/s whose lane prediction does not follow its turn (lane heading 1 s on more than
   0.15 rad from where the turn takes it) is predicted on its turn instead (`_on_turn`: yaw rate fading with a 1.5 s
   time constant, at its speed). Counterpart of PDM-Lite rolling cars on with a bicycle model from their steering.
2. `nmpc/src/constraint/crossing.cpp` (`cross`): crossers' boxes grown as PDM-Lite grows them with forecast time
   (length × max(1.2, 1.5 t/2 s), width × max(1.0, 1.3 t/2 s), above 1 m/s), never less than the old fixed growth.
3. `nmpc/src/constraint/crossing.cpp` (`cross`): **the forecast window is fresh every plan** (2 s from now, as
   PDM-Lite checks each tick), not counted down from the set-off. Replayed on route 103's scenes: the start is now
   dropped at 12.7 s (4 m/s), braking short of 3873. If the car can no longer stop short, the existing commitment
   ("no stopping short of their path now, going on") still applies. `CROSS_SETOFF_WINDOW=1` in the environment
   brings back the old window for comparison; `CROSS_DEBUG=1` adds each crosser's moments against the judged drive
   to the notes.

Notes: change 1 (yaw-rate prediction) came from the wrong first reading of route 103 and did not change it
(r103_turn1: still 60, the same collision). It is kept, since a turning car's lane prediction can be wrong in the
same way, but nothing has shown it helps yet. Route 10 at 100 with changes 1 and 2 (r10_turn1).

**Result of change 3.** r103_fresh2: **100**, route 100 %, no infractions (r103_fresh1 was cut off at 6.3 s by
CARLA being shut down, not by the agent, and is not a result). Route 10 with change 3: **100** (r10_fresh2). Route 210 with change 3: **100** (r210_fresh2), no candidate hysteresis added.

### 24 Nov — the crossing commitment

**Sweep first.** All 44 types, one route each, on this code (`scenario_sweep_nov24/report.md`): 31/44 pass, mean
84.8 (85.5 on the 15 Nov 39; 82.2 then). Changes 1-3 did not hold on one run: 103 at 60, 10 at 60, and 18 at 25
(a pedestrian), all the same way.

**What the logs show.** In `cross`, "past stopping short of their path" was `front0 + v0²/2|a_min| > s_gate + 0.5`.
`s_gate` (the nearest any crosser comes) is clamped to the front, and the wait point `s_hold` is searched up to 8 m
past it, so a car crept up to its wait point read as committed from 2.15 m/s (a_min −4.6). It then went on at full
throttle into a gap that had shut: route 10 at 2.4 m/s (hit by 3750), 103 at 2.5 m/s (3891), 18 at 4.3 m/s ahead
of pedestrian 3697, speeding up to 9 m/s into them.

**Change 4** (`crossing.cpp`, `cross`):
- The forced commitment ("no stopping short ... going on") only when the car cannot stop by
  `max(s_gate, s_hold)`, the furthest point it may wait at. The note now gives both distances.
- Never with a pedestrian among the crossers.
- Waiting given up (base `hopeless`) still on the old test (`past_gate`). With the new test there too, route 29 swapped
  cross/merge/base mid-turn and left its lanes in 2 of 3 runs (`r29_commitfix1-3`; 0 of 2 without).

**Results** (`results/pdmgap/r<route>_commitfix*`; A/B in `commitfix_ab/`):

| Route | Sweep | Change 4 |
|---|---|---|
| 10 | 60 | 100, 100 |
| 18 | 25 | 100, 100 |
| 63 | 50 | 100 (one run) |
| 29 | 100 | 100, 100, 100 (final version) |
| 103 | 60 | **60**: a different fault, below |

- Regression on the first version: 0, 1, 8, 9, 13, 17, 25, 54, 113, 122, 193, 210, 114 all 100.
- 4 and 6 failed once each on the overtake wait (todo 22). 4 fails without the change too; 6 passed both repeats.
- 208 is 1 of 3 with the change, and 49.9 and 100 without: it varies either way.
- Offline suite: the same failures as before the change. `merge_from_rest_0/2@local` straddle the 50 ms p95 limit
  run to run (48.6-51.3 ms) with identical driving.

**Open: route 103.** The gap is now taken honestly (16.75 s, `cross: clear, from 0.0 s, ahead of 3881`, from
0.9 m/s), but it is judged on the next 2 s only (`cross_forecast`), while the conflict is about 20 m and over 3 s
off. Car 3881 struck the side at 19.2 s at 9 m/s. The candidate fix is to judge until the judged drive is through
the conflict, not a flat 2 s. That undoes the point of change 3 (PDM-Lite's 2 s each plan) and tightens every gap
(route 19 already finds none), so it is left for a decision.
