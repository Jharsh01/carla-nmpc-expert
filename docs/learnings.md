# Learnings

What the work has taught, each with the evidence and what was decided. Newest first within each section. Add to it
whenever a run, a test or a dead end teaches something not obvious from the code. Open work is in
[todo.md](todo.md); how everything fits is in [architecture.pdf](architecture.pdf).

## SimLingo

- **SimLingo's GNSS frame is not CARLA's.** The leaderboard does not give the GNSS reference latitude/longitude, so
  SimLingo estimates it (`_init`, fsolve on the first plan point). On Town12 its frame was 497.6 m off CARLA's in x
  (route 0, 29 Oct). SimLingo does not notice, since its route goes through the same conversion; anything mixing its
  pose with CARLA's ground truth does. Decision: the NMPC plans in the car's own frame and never uses a global pose.
- **Its predictions are car-relative and complete enough to plan on.** `pred_route`: 20 points about 1 m apart (x
  forward, y right); `pred_speed_wps`: 11 points 0.25 s apart, which may or may not start at the car
  (`simlingo_ref.speed_reference` handles both). It predicts every tick (20 Hz).
- **Its path is short.** About 20 m: at speed that is under 2 s, while the NMPC looks 5 s ahead and the behaviour
  layer looks for actors 160 m ahead. Past it the path must go on along the lane (below).
- **Its restart creep forces throttle after a long stop** (`stuck_threshold`), which would override the NMPC.
  Turned off in the agent.
- **`LingoAgent.destroy()` raises** (`cfg.data_module.encoder` is missing from its config). Harmless; caught.

## The path and the frame

- **Forcing the path through the car makes it weave** (route 0, 31 Oct, results/bench2drive/path_overlay_route0;
  `path_points` joins the car's origin to SimLingo's line). SimLingo's line is steady in the world: each new
  prediction lands 6-8 cm RMS from the last at 2-10 m ahead. The car is 5 cm off it at the median and 15 cm at p95,
  and the join then bends: curvature 0.047 1/m (p95 0.13) over the first 6 m against 0.013 over the next 12, and the
  path's heading at the car 8.06 deg RMS off the car's. On the line as predicted it is 1.42 deg. Re-solving 103 logged
  plans offline with the line kept where it is (no actors, same car states, open loop): steering RMS 0.068 -> 0.037
  rad, plan-to-plan change 0.079 -> 0.046. Replay against logged steering: correlation 0.74, so the size is
  approximate. Not the cause: SimLingo's 1 Hz update (steering moves no more just after it), odometry (3 cm, 5 cm,
  0.02 deg over each hold against the true pose; the signs are right).
- **A straight continuation past SimLingo's path is wrong in bends.** The corridor (from the road) drifts sideways
  along it, so the NMPC treats a bend as a lane shift: `curve@local` drifted 0.54 m starting 40 m before the bend,
  and entered it too fast. A lead in the bend would project metres off the path and be missed. Decision: continue
  along the map's lane for 160 m.
- **The path must reach as far as the behaviour layer looks.** With an 80 m extension, an oncoming car 100 m ahead
  projected past the path's end, its distance counted as a sideways offset, so it was not seen as oncoming and the
  car pulled out too early (`parked_car_wait@local`).
- **Kinked paths stall the NMPC.** An emulated SimLingo path joining the lane with a linear ramp had kinks at the car
  and 10 m on; starting from rest beside a parked car the plan stalled. A smooth (cosine) join fixed it. Real
  SimLingo paths are smooth, but a kinked reference is worth guarding against.
- **The dense route the leaderboard keeps on the agent is privileged** (`org_dense_route_world_coord`, lane centres
  every metre): a SENSORS-track agent is meant to get only the sparse plan (50 m, GPS). The route comes from
  SimLingo; only the route's end is taken from the sparse plan.

## The world model and CARLA

- **A destroyed actor looks alive, at the world's origin, to every handle but the one that destroyed it** (checked on CARLA 0.9.15,
  1 Nov). `is_alive` stays True for good, `get_location()` gives (0, 0, 0) with no error, and it leaves `get_actors()` one tick
  later. On the destroying handle reads raise. So the list is the only test: tracks not in it are dropped at once (`Actors.detect`).
- **A destroyed actor stayed in the scene for 1.5 s as a phantom crossing car** (fixed 1 Nov; route 0: 15 of 43 stops). The scenario
  destroys the cut-in car after 30 m (`parking_cut_in.py`). Its track was kept for `keep` with its last position and speed,
  so `_follow_lane` ran (`actors.py:197`) on the origin: the waypoint is a road near the origin, and the fading offset takes the prediction from the old position at
  t = 0 to that road. So the "3715 m in 5 s" of actor 3697 is the distance to the origin: predicted metres less distance to
  the origin is 85 m on all of route 0's runs and 81-86 m for each stream car on route 1. It lasts 7 plans each time. The first
  sample's heading is that road's, so it reads as a crosser "in the lane from 0.0 s to 0.0 s", 12 m ahead and standing still; the
  car brakes for nothing, as replayed offline. On route 1 it fires for every stream car, every 3 s.
- **Under about 6.5 m/s the brake is 26 m/s², not 7.** Below it the gearbox drops to first and the car sheds 1.3 m/s a tick
  (results/identify/runs.csv, brake from 7.5 m/s; the same on route 0: -7 asked, -20 measured, the pose agreeing). It holds with the
  brake at 0.03, and in the identify runs brake levels from 0.1 reach 21 m/s². `_clean`'s median hides it: the raw table's
  -17.4 at 7.5 m/s is taken for noise. The plan does not know: a slow-down it asks for ends at rest, and every stop here is
  a skid to a stop in about 0.3 s. Tyre friction is 3.5.
- **CARLA's bounding boxes for `static.prop.mesh` actors are wrong.** Bench2Drive spawns its background parked cars
  that way (`route_scenario.py`, `spawn_parked_vehicles`). A 5 m Charger reports half-extents 1.48 × 1.94 m; on
  Town12 they came out 2.0 × 4.3 m, a car turned sideways across the lane. Decision: take them as 4.8 × 2.0 m parked
  cars along the actor's heading.
- **Actors vanish mid-tick.** The scenario destroys actors in the same tick the world model reads them. Any CARLA
  error on an actor drops its track.
- **The leaderboard adds GNSS noise** of 5e-6° per axis (about 0.5 m per sample), unbiased.
- **The scenario plant is not the dynamic bicycle.** `sim/urban/scenarios.cpp` uses its own kinematic bicycle with
  a 0.25 s lag on acceleration and a 0.05 s rate-limited lag on steering. The dynamic bicycle and tyre model drove
  nothing and were removed.

## The NMPC and the behaviour layer

- **Two layers since 10 Nov: `nmpc/` and `middle_layer/`** (core/urban and expert/world_model are gone). The middle
  layer is perception: sensors in Python (actors.py, map.py, was route.py, sight.py) and their post-processing in
  C++ (tracks, classify, lanes, left_dir, right_dir). The NMPC: framework.cpp (the optimisation), cost.cpp,
  planner.cpp, and src/constraint/ with each manoeuvre's rule and its rows side by side (lane, movers, follow, stop,
  crossing, overtake, turn, grip; candidates.cpp builds the candidates). Stop lines and the traffic rules' state
  moved from perception to constraint/stop. Every tunable is in nmpc/include/nmpc/shared_param.hpp. Python names are
  unchanged (expertctl.Planner, PlannerOptions, UrbanNMPC). Checked: all 22 offline traces identical. Line
  references to behaviour.cpp, sensor.cpp or constraints.cpp below predate the move.
- **The behaviour layer is three files (9 November):** `sensor` (the Scene into path coordinates, classification,
  traffic-rule state: a `Percept`), `constraints` (the candidate Problems from a Percept: corridor, gates, leads,
  movers, the borrow's clear check) and `behaviour` (the step: those two, the parallel solves, the choice).
  `Behaviour::Options` inherits `Constraints::Options`, which inherits `Sensor::Options`, so the Python
  `BehaviourOptions` is unchanged. Older line references to `behaviour.cpp` below predate the split. Checked: all 22
  offline scenario traces identical to before, timing aside.
- **Route 1 waited for oncoming traffic in a lane it never needed** (split_r01 and sides_r01: 30.3 % and 31.9 %, then
  room_r01: 100 % in 20.5 s, 10 Nov). While SimLingo changes into the lane on its left (our way), the band takes in
  both lanes, but its "left lane" was the neighbour of the lane under the path: the lane inside the band, our way.
  Going round on the left was then judged against the oncoming lane beyond the band, and it never cleared. Three
  changes: (1) `route.py` gives each section the lanes on both sides (width, direction, allowed), each taken beyond
  the band's outermost lane on that side; (2) `constraints` goes round on either side where there is a lane, and a
  lane our way is judged on traffic beside or behind (`lane_gap` over `merge_time`; traffic ahead is followed), one
  the other way on oncoming traffic as before; (3) `sensor` takes a parked car that leaves the car room past it
  within the band ("room beside it") as something to keep clear of, not a blocker. (3) is what fixed route 1: the
  car never stopped. SimLingo turning back to its old lane (9.3 s in split_r01) followed our stopping the car half
  way, not the other way round.
- **Room beside a parked car counts only in lanes running the car's way** (`LaneSection.way_lo/way_hi`, 10 Nov).
  Where SimLingo's path goes into the oncoming lane the band takes that lane in too; the "room beside it" rule then
  saw room there, the parked car stopped being a blocker, so there was no borrow and no oncoming check: the NMPC
  followed SimLingo into the oncoming lane, and an oncoming car in the band was a lead, to stop head-on for (the
  route 4 crash). Found by reasoning, not seen in a run. The behaviour layer's step is now `Planner`
  (core/urban/planner), Python `expertctl.Planner` / `PlannerOptions`.
- **Acceleration limit 0.5 g** (`UrbanNMPC::Options::a_max` 4.905 from 3.0, 10 Nov; g05_r014). The overtake's clear
  check now judges the pass at the same a_max (`pass_accel`, 1.5, is gone). The NMPC asks for up to 4.9 m/s^2 (3.0
  before); measured up to 5.6-6.8 against 4.3-4.8. Routes 0 and 1 still 100 %, route 4 28.8 % as before. Offline:
  no new failures; stops and starts firmer (jerk 11 to 14 m/s^3, against jerk_max 15). The MKZ makes 0.5 g only
  below about 10 m/s at full throttle (5.4-6.8 m/s^2 to 7.5 m/s, 4.6 at 10, 3.4 at 15, 2.9 at 20;
  mkz2020_actuation.json): above that the plan asks for more than the car can give, and the clear check judges a
  faster pass than will be driven. Urban limits here are 8-14 m/s.
- **The acceleration limit follows the speed** (10 Nov): `VehicleParams` carries the measured full-throttle table
  (`tables.a_drive_max` in mkz2020.json, docs/vehicle_parameters.md). Each solve bounds a by min(a_max, the table at
  the speed now), held over the horizon (`UrbanNMPC::a_limit`), from the acceleration the car already has down at the
  jerk limit: a box bound is hard, and the car was logged at 6.8 m/s^2, so a bound below that at the first step would
  make the solve infeasible. A constraint a <= table(v) in the problem was the alternative; per solve is simpler and
  the speed changes little in 0.1 s. The overtake's clear check instead drives the table through the pass
  (`Constraints::drive`). At urban limits it hardly matters (from rest to 13.9 m/s over 30-80 m, 0.02 s against a
  constant 4.9); it does on faster roads, where the table falls to 2-3 m/s^2.
- **Seeing far enough to overtake** (10 Nov). An overtake past a blocker 15-20 m ahead from rest needs 87-117 m of
  oncoming lane seen clear at 30 km/h, 100-140 m at 50 km/h (the pass, oncoming_gap 20 m, and what an oncoming car at
  the limit covers meanwhile). The world model reported vehicles to 60 m only, and nothing told "clear" from "not
  seen". Now: vehicles to 150 m (LOOK_RANGE in the agent); a forward CARLA depth camera (expert/world_model/sight.py,
  a stand-in for a depth sensor, outside the leaderboard's sensor list, not seen by SimLingo) gives how far along the
  lane on each side the car sees: the lane's points from the map, 1 m above the road, projected into the frame, seen
  until one is out of frame or behind something nearer. The scene's sight_left/right is that, capped at LOOK_RANGE;
  the constraints put an oncoming car at the limit at the edge of sight on an oncoming lane ("blocker: left lane seen
  only N m ahead, waiting"). The leaderboard's SENSORS track allows only RGB cameras, lidar and radar; a
  leaderboard-legal version would need depth from RGB (a network) or stereo, both coarse at 100 m.
- **On Town12 a camera image's own transform is wrong** (sight_r410, 10 Nov): `image.transform` of the depth camera
  put it at (173, 319) with the car at (1173, 5319), off by 1000 m and about 5000 m, its rotation right. Every lane
  point then lay about 5000 m ahead: route 4 read 0 m of sight on every plan, route 1 a meaningless 150. The camera is
  now placed from the car's transform and its mount, in double precision (`sight.world_to_camera_of`). The frames
  saved then (SIGHT_DEBUG=<dir> dumps a few) give route 4 74-80 m at the start, cut by something solid across the
  oncoming lane at 70 m.
- **Six new routes, one run each (results/bench2drive/explore_nov8, 8 Nov, with video):** 2 HazardAtSideLane 100 %,
  7 ParkingExit 100 %; 4 ConstructionObstacleTwoWays 22.8 %, 6 AccidentTwoWays 36.1 %, 9 OppositeVehicleRunningRedLight
  46.4 %, 13 NonSignalizedJunctionRightTurn 38.5 %, all four on the watchdog, no collisions.
- **Parked cars count as oncoming traffic, so `borrow_left` is never clear on two-way roads** (routes 4 and 6). Every
  opposed track that is not a blocker, crosser or lead goes into `oncoming` (`behaviour.cpp:218`), parked or not. Both
  routes have a row of parked cars on the far side, 9 of them in the left band (e 2.6-6.0) on every plan of the wait, so
  "blocker: oncoming traffic, waiting" holds for good (227 and 273 plans). The real flow is not the cause: on route 4
  no moving oncoming car was within the 60 m seen from 39.4 to 47.5 s, and the car still waited. SimLingo meanwhile
  wants out (offset 2.4 m, no stop asked on route 4).
- **Routes 4 and 6 after the parked-car fix (9 Nov, one run each):** plain SimLingo + PID finishes both (100 %, 29.8 s
  and 23.8 s; results/bench2drive/r46_simlingo_pid), so the NMPC layer is what fails them. The opposite flow
  (OppositeActorFlow) sends a car every 70-149 m at the limit, under BasicAgents that brake for what is in their lane. What
  held the car, one cause per run on route 4 (r4_*): (1) it crept out at SimLingo's speed, which slows to a stop while it
  waits on the same traffic, switching base/borrow_left every plan or two, and the next car stopped nose to nose with it
  half across (31.9 %; route 6 the same, 36.9 %); (2) the clear check took a 5 m/s pass over the 4 s of the tracks, so
  a car 60 m off counted as clear; (3) an oncoming car on SimLingo's path (already out in the other lane) is a lead, not
  oncoming, and was not checked at all: a borrow began with it 50 m off, the car stopped half across and was struck
  (25.8 %, the only collision); (4) `lane_path` took the oncoming lane as the car's own once it was in it, the blocker
  went out of its lane and the car lane-kept head-on into the flow (36.4 %); (5) between the cones and the cars parked
  opposite (2.9 m apart) the circles leave no room: the car's cover 1.23 m against a 0.92 m half-width, a parked car's
  1.28 against 1.0, plus 0.2 m each, so no plan fits where the car has 0.5 m a side (28.8 %); (6) where SimLingo's path
  changes lane the band takes in both lanes, and the cars parked opposite became blockers: base waited behind them
  through clear gaps, and the row made the pass 86 m long, so any oncoming car called it off (27.3 %, 30.3 %); (7) with
  SimLingo's path already in the left lane at the cones, the lane there has no left, so the pass was never offered
  (27.3 %). Each is fixed in `behaviour.cpp` / `route.py` (pass_accel, pass_progress, opposed leads in `oncoming`,
  `lane_path` back to the car's lane, still things as corridor edges in borrow_left, far-side stills never blockers,
  the left lane looked for back to the car). The last, (8), is open: todo 00.
- **On a left turn, oncoming through traffic is held as a cut-in lead, not a crosser** (route 9, at rest from 25.8 s,
  SimLingo asking to go on every plan: 3 m/s more than the plan). The path turns 12 m left; cars coming the other way at
  e 6.3-6.6 are predicted into it at 3-5 s, and as `crossing_kind` is read at t = 0, when they are opposed, they become
  leads (144 of 149 plans), one after another from the stream. Plans with no note still kept the car within 0.1 m,
  alternating with plans that creep 0.7 m: not explained, needs a replay.
- **Route 13 is held by SimLingo and the behaviour layer together**: SimLingo asks to stop on 142 of the 154 plans of
  the wait; every plan has the stream (flow 8 m/s, 21-26 m apart) as crossers "to inf", the merge case of todo 0.
- **The hard stop under 6.5 m/s shows on every route that stops** (todo 2b): a -20 m/s² on routes 1, 4, 6, 9 (min a -19.7
  to -20.9), each from a_ref near -7.
- **SimLingo's move round the side-lane hazard waits about 10 s in lane** (route 2, still 100 %): SimLingo's line is 3 m
  left from 12.95 s, the car stays within 0.3 m of its lane to 19 s, stops twice and creeps at 1.5 m/s heading 8 deg the
  other way, and is across only by 24.5 s. No blocker or borrow candidate: todo 10's held-back overtake.
- **Route 1's swing at the end starts with a stop beside the parked car** (results/bench2drive/repro_r1_video, 8 Nov, 100 %
  but visibly weaving from about 19 s; the same weave in nokink_hold and repro_r1, so all three runs). At 10.95 s SimLingo
  turns back to the route lane level with the parked car 3697 (its rear 2.6 m ahead of the car's centre). In the new lane 3697
  is a blocker; `borrow_left` is refused ("oncoming traffic, waiting"), so `base` keeps `stay_behind`'s lead at
  `s_lo - 4` m, 1.4 m behind the car's own front: a gap already broken, so a_ref -7 and a stop in 0.2 s (a -20 m/s², todo 2b)
  in the passing lane at 11.55 s. Stopped there, SimLingo's next predictions keep the passing lane, and it stays in it to
  y 5196, 40 m from the route's end (the target point: route 1 is 134 m, under the leaderboard's 200 m downsampling, so
  its only target is the end). The late return is then a closed loop between SimLingo and the NMPC: SimLingo's line goes
  3 m across in 10 m, the NMPC follows it to 10-13 deg of heading, and the next prediction, made at that heading, picks
  the other lane (seen in all three runs: back to the passing lane at 77-80 deg, to the route lane at 93-95). Plain
  SimLingo + PID (results/bench2drive/r1_simlingo_pid, same day) has no stop and no weave: it waits behind 3697, dodges
  round it and is back in the route lane by y 5226, heading under 1.1 deg after. Not a frame error: the lane-keeping line
  lands within 0.3 m of the lane, and 0.3 s of latency at these yaw rates moves a point 10 m ahead about 0.35 m.
- **Keeping SimLingo's line where it is and not driving failed plans finishes route 1** (`path_points`, `expert/plan_hold.py`, candidates ranked solved first; results/bench2drive/nokink_hold, one run each at 2 Hz, 2 Nov). Route 1: 100 % for the
  first time, 21.85 s, no infractions, no stop after the start, largest heading 14.9 deg, in the left lane by about 8 s, past the parked car, and on in lane keeping at 8 m/s. Failed plans 13 of 231 to 3 of 109; while moving in a manoeuvre 8 of 21 to 2 of 48;
  median distance of the plan from the line 1.22 to 0.72 m. Route 0: 100 %. Route 8: 41.0 % (43.3), 2 m less, held by crossers as before; it now stays in a manoeuvre on 197 plans against 42. Route 10: 30.4 % (35.5), but it had no manoeuvre plans and
  no failed plans, so neither fix acted on it: same crossers, run-to-run difference, and at rest 30 s now ends it before 70 s. Both still need todo 0. One run of route 1 is not a margin (repeat runs: below).
- **Route 1's solves fail because the kink makes the path coordinates singular** (route 1 at 2 Hz; replay of 7.35-8.15 s). The model divides by `1 - kappa e` (`urban_nmpc.cpp:228`), which must stay positive: the car
  must be inside the path's radius of curvature. At 7.55 s a new prediction moves the line 1.06 m (+0.37 to -0.69 at the car), the first point kept is (0.2, -0.69), so `path_points` joins at 74 deg: radius 0.2 m, heading error
  61 deg at t = 0, and `1 - kappa e` goes down to -0.85 in that plan, -5.15 in the next (normal: 0.76-1.54). FATROP then takes steps of 1e-3 and stops at `max_iter` 100, the violation still 2-4 m, the status UNKNOWN. With the
  line kept where it is: radius 1.8-6.3 m, `1 - kappa e` 0.87-1.08, the plans of 7.35-7.75 s solve in 11-35 ms, against 38-100; those after that start from the real run's swerve, so they say little.
  Ruled out as the cause: car 3712 (dropped: the same plans fail), the warm start (cold: 2 of 8 solve, against 4), `max_iter` (300: 6 of 8 "solve", at 200-285 ms, 7 m off the path).
- **Driving failed plans is what turns route 1's lane change into a swerve** (route 1 at 2 Hz, results/bench2drive/simlingo_2hz). The first turn is fine: heading steady at 11-12 deg to 7.35 s, -1.9 deg in all
  under the good plans of 6.95-9.35 s. Then seven plans in a row fail (7.55-8.75 s) and the car takes them: +21.1 deg, to 42 deg. A failed plan took 110-153 ms against 30-50 ms, with up to 5.9 m of corridor slack in the
  replay. Its steering is not to be trusted: replayed, the plans of 7.55 and 7.75 s gave the opposite sign (-0.12, -0.11 against +0.13, +0.25). Why they fail, beyond the kink and the mover above, is not shown:
  status SOLVER_RET_UNKNOWN (iterations not reported). Manoeuvre plans failed while moving: 7 of 18 at 2 Hz, 5 of 10 and 1 of 5 at 1 Hz.
- **In a lane change, a faster car behind in the target lane is only a mover, so the plan dodges it instead of deciding the merge** (route 1 at 2 Hz, results/bench2drive/simlingo_2hz, plan of
  6.95 s, 7.1 on the video's bar; replay, open loop, its offsets smaller than the log's). SimLingo merges ahead of 3712, about 5.5 m behind and closing at 4.4 m/s (10.1 against 5.7), so about
  1.3 s. `behind_now` sends it to `add_movers` (`behaviour.cpp:199`). The plan goes full throttle and up to about 2 m right of the line. With 3712 removed: acceleration 2.44 to -0.68,
  offset at 2 s -0.34 to +0.26 m. With 3712 and the kink both removed, every plan to 7.55 s solves with corridor slack 0; with only 3712 removed the failure at 7.55 s stays, so the kink is
  still needed. Lead 3705 removed: no effect on the offset's cause. The car is slow here as the plan held 5.7-6.5 m/s against the 9 or so SimLingo asked; why is not isolated.
- **SimLingo at 2 Hz changes nothing on routes 0, 8 and 10 and leaves route 1 worse** (`SIMLINGO_EVERY` 10, results/bench2drive/simlingo_2hz, one run each, 2 Nov; 1 Hz:
  rate_06, stays_out_body). Route 0 100 %, 8 43.3 %, 10 35.5 %, as before, with 0 failed plans of 350 on 8 and 10 (2 and 3 at 1 Hz). Route 1: 24.3 % at penalty 0.88 for
  driving outside the route's lanes (score 21.3; 28.8 at 1 Hz, no infraction): the plan fails from 7.55 s and the car goes past SimLingo's line, y 5.9 against its 3.5 at 8.75 s, to rest
  in the oncoming lane at y 6.9, 38 deg, 9.35 s. The same swerve as at 1 Hz, sooner. The plan's median distance from the line while moving in a manoeuvre fell, 3.1 to 1.2 m, so the
  faster line does help the plan track it, on only 10-21 plans. Not yet shown why it swerves sooner: every new line is a new join to the car (todo 3), now twice as often.
- **The steering-rate limit held inside a plan but not in the command, and holding it does not fix the kink** (results/bench2drive/stays_out_body, rate_06,
  rate_03; route 1 and 0, one run each, 1 Nov). `delta_rate_max` bounds each plan, but a new plan could start elsewhere: route 1's command reached 8.26 rad/s,
  over 0.6 on 38 % of ticks from 8.4 to 10 s; route 0's 2.52. `rate_limited` in the agent now holds it (0.6 max on both). Route 0 unchanged (100 %). Route 1 no
  better: 28.8 % at 0.6, 22.8 % at 0.3 (plan and command both), and the plan's median distance from SimLingo's line while moving in a
  manoeuvre went up, 2.2 to 3.1-3.2 m. It ended at y 5.7, 72 deg at 0.6 and y 4.6, 33 deg at 0.3, against y 1.5, 11 deg. A rate limit slows the response to
  the kink's false heading error; it does not remove the error, and correcting later needs more room. Kept at 0.6, the value the plans assume; 0.3 rejected.
- **A car counts only if it intends to use a lane the ego is using** (`Actors._stays_out`, `Route.ego_lanes`, `Actor::stays_out`; 1 Nov).
  Decided on the map, not from boxes across the path: its lane at each predicted point against the path's lanes level with it, and whether its body
  reaches 0.3 m into one of them or it moves towards one at over 0.3 m/s. Junctions, cars across their lane, parked cars, bikes, walkers and objects
  are classified as before; `borrow_left` still sees them. **The ego's lanes must include those its body is in, not only the path's:** the first version
  (results/bench2drive/stays_out) took the nose over the double yellow on route 1 and hit oncoming 3713, flagged as staying out, its first collision.
  With that added (results/bench2drive/stays_out_body, one run each): route 0 100 %, one stop for the real cut-in; route 1 28.8 % (30.3), no infractions, the
  7 s false stop and the swerve across the double yellow gone; route 8 43.3 % (43.3); route 10 35.5 % (35.5), both still held by junction crossers, as
  expected. Route 1 now brakes at 9 s, mid lane change, to rest at y 1.5, then waits for good: the blocker holds it, and SimLingo itself asks to stop
  on 123 of 145 plans. Replay at 8.55-9.35 s (less exact here than for the earlier run: steering off by up to 0.35 rad at one plan): keeping the line un-kinked
  takes the plan from -7 to at most -3.2 m/s² with no failed solves; dropping lead 3705 alone changes nothing. So todo 3 is next.
- **A reclaimed solver slot plans from a stale position, and a failed plan can still be chosen** (found reading f14a0aa, 1 Nov;
  reproduced on the real `Behaviour`, a 598-piece straight, fixed route). `behaviour.cpp:391-393` gives a candidate the slot with its
  label and no reset, and that slot's `s_last_` is from when it last ran, so `path_state` searches only -30 to +60 m round it. The
  second time `borrow_left` appeared its plan began at s 163 with the car at s 335; the solve failed and it was chosen anyway (769
  against 940), since the choice reads slack and score, not `Plan.success`. The agent is safe from the first part, as `set_route`
  clears `s_last_` on every slot each plan; fixed-route use, such as the scenarios without `@local`, is not. The second part reaches the agent.
- **The losing candidate sets the step time** (`URBAN_VERBOSE`, f14a0aa, 1 Nov). Threads join before scoring. In
  `parked_car_overtake`, `base` takes 50-57 iterations and 55-61 ms on a problem it cannot meet (slack about 5.2), while the
  chosen `borrow_left` takes 10 iterations and 12 ms; in `crossing_pass` it is 103.8 ms against 12.8. This is what puts both
  `parked_car_overtake` variants over the 50 ms check (56.1 and 50.3 ms p95; the other 20 of 22 runs pass).
- **Eight mover slots are eight circles, about 2.7 cars.** A car takes three. Given 12 circles, `n_movers` came back 8.
- **The model has no guard at `1 - kappa e_y = 0`.** On a path of curvature about 1/3 1/m, e_y 2.0 solved, 2.9 failed at 0
  iterations, and 3.2, past the singularity, reported success after 71.
- **Route 1's lane change is undone by the path, not by the traffic in the lane it goes to** (results/bench2drive/fix_video, analysed
  1 Nov; the logged plans replayed through the real `Behaviour` on a straight 4-lane stand-in for the map, open loop: bands, notes and
  steering match the log, steering within 0.03 rad through the swerve). The road is 2 lanes our way (y 0, 3.2; stream at 8 m/s) and 2
  oncoming (y 6.6, 9.9), so the lane SimLingo moves to is not oncoming, as this file and todo.md said. Earlier reports' "waits beside the parked
  car" is wrong too: the car stands across the double yellow at y 5.3, 41 deg to the road. Three things in turn:
  (1) **Stop, 6.55-7.15 s.** SimLingo moves left and asks for 8-10 m/s. Its line slants about 20 deg, which turns the box of oncoming car
  3709, in its own lane throughout, to `ext_e` 1.58 from 0.90, and the band's left edge jumps from 2.6 to 3.4 at the same place (`Route.lanes`
  takes `max` of offsets measured at other points on the path). One sample, t = 1 s, is in by 0.17 m. That is enough: `opposed` makes it a
  lead, `urban_nmpc.cpp:457` clamps it to the car's front + 0.5 m, so the plan must stop in about 3 m (slack `ahead` 4.5 m, solve failed),
  and the 26 m/s² brake does the rest: 6.5 m/s to rest in 0.4 s. Without oncoming cars the plan keeps 4.5-6.7 m/s at 1 s; without
  the lead in the new lane, 3705, it still stops. Narrowing the band alone did not clear it in a rough test, as the box is most of it.
  (2) **Swerve, 11.75-12.95 s.** No actor causes it: slack is in `corridor` (1.4-5 m), and it stays with the oncoming cars, parked car
  or lead removed. Each new prediction (1 Hz) lands the line 0.2-0.4 m from the car, and `path_points` joins the car to it (the kink
  above): the first metre runs 19-30 deg (44 deg on the spline), the next 2 deg. The plan's model then sees the car 50 deg off the path and
  bound for y 1.0 (11.75 s), so it steers left at the 0.6 rad/s limit; the real car, 7 m/s and 0.5 rad, goes left to y 5.3. SimLingo's line stayed in
  the lane at y 3. With the line kept where it is, at the same logged states: road-wheel 0.02-0.10 from 0.12-0.30 at 11.75-11.95 s, corridor
  slack 0. Failed plans at 12.15 and 12.35 s (4.2 m off the path) were driven anyway.
  (3) **Held for good, 13-70 s.** On a path 41 deg across the road the band is [-4.4, 6.4], every lane, so passing cars are "cut-ins" (note on 281
  of 285 plans); SimLingo asks to stop on 7 of them. With the moving cars removed the replayed plan drives off.
- **Without the two false stops route 0 does not stop at all; route 1 does not get better** (results/bench2drive/fix_rear_ghost,
  fix_ghost_only, fix_rear_ghost_70s, 1 Nov; one run each). Route 0: no rest after the start, 22.5 s against 30.55, 100 %, plans
  failed 3 of 112 against 13 of 153, slowest 1.1 m/s, for the real cut-in. Route 1, to 70 s: 30.3 % before, 27.3 % with the phantom
  fix, 24.3 % with both, all behind the same parked car (33-41 m), so the fixes do not solve it and may cost a little: the false
  notes let it edge on between stream cars. With the at-rest watchdog on it ends at 43.85 s on 21.3 %, as the odd creep no
  longer resets the watchdog. Cars from behind are now movers, which is what holds it (todo 0). A second run with both fixes
  (results/bench2drive/fix_video, Epic quality, the runs above Low): route 1 30.3 %, 42.5 m by 20 s then at rest for 52 s, so the
  differences above are noise, not a cost of the fixes. Route 0 100 % in 22.7 s, with one stop of 0.5 s at 9.5 s for the real
  cut-in: it can still come to rest, and the zero stops of the first run are not a guarantee.
- **A car 18-22 m behind made the car stop dead in an empty lane** (fixed 1 Nov: `behind_now`; route 0, 25 of 43 stops in the 15
  lane-keeping runs; reproduced offline on the real `Behaviour`). `project` (behaviour.cpp:114) gives a car behind the path's start
  e = its distance, so it is "not in the lane now"; its prediction then enters the lane, and `inside` (:187) compares that
  with where the car's rear is now, as if the car would stay there, so it counts as a cut-in (:198). The lead sits behind the
  car and is clamped to `front_now + gap_min` (urban_nmpc.cpp:457). It bites once `t_in` is inside the 2 s horizon: `a_ref` went
  +0.44 at 2.2 s, -4.15 at 2.0 s. Offline at 7.9 m/s: no effect at under 18 m (a mover) or over 22 m (past the horizon), a
  -7 plan to a stop between, even for a follower at the car's own speed, which can never catch it. Every note `s 0.0 m`.
- **A car at rest inside a parked car's clearance stays there for good** (reproduced offline in closed loop on
  video_route0's logged scene: 0 m in 12 s). A parked car needs 1.31 + 1.28 + 0.2 = 2.79 m between circle centres; in the lane
  at 2.64 m that is e <= -0.15, and the corridor gives e >= -0.23, so the slot past a row of parked cars is 8 cm wide.
  At speed the plan threads it. From rest outside it, going forward deepens the slack, so the plan stays or reverses,
  v(1 s) < 0.2, and the car never moves, with the hold rule on or off. From e -0.15 it drives off; from -0.10 it moves 1 m. Stopping
  where no parked car is alongside is fine (26.4 s, a gap in the row, any e). The old path started at the car, so e was
  always 0 there, which is why those runs stalled and lane keeping does not: the nudge survives. All 15 runs still stop at
  18.7 s beside parked cars at e about -0.14, a few cm from it, so 15 of 15 is not a margin. Full lock is not the cause:
  the scene stays stuck from 0 or -0.95, and neither is gravity in the IMU (`a` reads -0.16 at every rest, `a_ref` -1.00 is the
  hold rule). Not reproduced: video_route0_oct31's own stall (nothing near in the logged scene; that log has no path).
- **Five of route 0's seven 30 s stalls were false blockers.** timing_route0, _async, _b, _c and _h2 (lane bands 3.5-5.3 m
  wide, before the road-edge fix) took a parked car beside or just ahead of the car as a blocker. `stay_behind` puts the lead
  4 m behind the blocker's rear, level with the car or behind it, and it is clamped as above, so the car can never move
  (reproduced on timing_route0_h2's scene, and it drives with the true lane). The other two are the bullet above.
- **In steady traffic the behaviour layer holds the car, not SimLingo** (results/bench2drive/intent_z, 31 Oct). SimLingo
  asks to stop on 17-28 % of plans on routes 1, 8 and 10. Routes 8 and 10 have a stream about 2 s apart, every plan
  has a crosser within 3 s, and `gate_buffer` widens each gate 1 s either side, so no gap is left. On route 8, 145 of 145
  plans also have a gate "to inf" (`t_out` is INF when the last prediction sample is in the lane): the stream runs down
  the exit lane, so it is traffic to merge with, but `crossing_kind` reads the direction at t = 0 only and calls it a
  crosser.
- **Route 8 (13 Nov, five runs, all ~25-36 %, watchdog at 70 s, no infractions): the lane path went straight
  through the junction, so the stream was known only 3.5 s ahead; and from rest the gaps sit just under the margin.**
  Runs: runup_r8 (tree as of 12 Nov) 33.2 %; lane8s_r8 (vehicles along lanes predicted 8 s, not 5) 36.3 %;
  lane8s_end_r8 (+ samples past the path's end ignored, + the `joining` fix) 25.5 %; routebranch_r8 (+ the lane path
  takes the route's branch at a junction) 33.2 %; gap15_r8 (+ MERGE_GAP=1.5) 25.5 %. Route % depends on where it
  stood when stopped, so it does not rank these.
  - Until 6.5 s the planner's path (`Route.lane_path`) ran straight on through the junction, 54 m, where the route
    turns right; it turned only once SimLingo's line did, ~19 m before. The stream's cars, which run down the lane
    the route turns into, cannot be mergers on a straight path, whatever the prediction horizon (8 s alone changed
    nothing). With `continuation` taking the branch whose end is nearest a point of the leaderboard's route, mergers
    are seen from 2.1 s and the car took a gap rolling at 5 m/s at 4.3 s, as plain SimLingo does.
  - The ego's light is red until ~8.9 s (stops: `red_light`) and the stream flows through red and green. That
    rolling gap was during red, so the plan braked for the line and it was dropped. After green, the car is at rest
    15 m back (`merge_run_up`), and the best gap per stream cycle scores 2.3-2.9 m against `merge_gap` 3 m: the
    phases repeat, so with 3 m it never goes (runup_r8, routebranch_r8: no merge after green at all).
  - With `merge_gap` 1.5 m a gap passes once per cycle (~2 s), and each is dropped within 0.2-0.6 s at ~0.1 m/s:
    the real launch is a few tenths slower than `run` models, and the kept gap's 0.5 m check fails (e.g. 12.95 s
    "in from 0.0 s", 13.15 s "0.3 m apart"). From rest the timing is too tight to keep a margin through model error.
  - A bug, fixed: `merge()` counted any drive as clear when `joining` (cars joining behind the ego) was non-empty,
    even before the entry. A hold after every seen car has no chasers, so it passed, kept the last gap's label, and
    marked base hopeless: lane8s_r8 at 11.3 s, "merge:3726" holding until 4.8 s, crept to 5 m from the entry and
    stopped with no run-up. `joining` now counts only past the entry, as `behind` does.
  - Samples projected past the end of the path are clamped there with e the full distance, so they read as out of
    the lane: an 8 s track running past the route's end failed "stays in the lane". `classify` and `cos_end` now
    ignore them.
  - Backing up for a run-up goes at ~1.4 m/s (v is logged 0 while reversing): 6 m costs ~6 s, three gaps.
  - Ignoring the stream in the decision only (`ignore_mergers`, nomerge_r8: 50.2 % route, 30.1 score, a collision)
    is the worst of both: the stream's cars in the junction are still kept clear of and followed, so after green
    the car crept 16 m at 1-3 m/s over 16 s and was struck at the entry by 3742 at 25.5 s (they never brake).
  - Merging 1 m behind the car ahead at its speed (follow1_r8, 33.2 %, no infractions; `merge_lead_gap` 1,
    `merge_lag` 0, Problem::follow_gap 1 m / follow_time_gap 0, `merge_gap` 2): after green a gap is found every
    1.5-2 s, against none at 3 m. Each is still dropped: at 12.55 s the merge plan crawled ~1.5 m/s for 2 s
    (a_ref -2.4) while the drive it was judged on went, so the ego came late (0.2 m to the car behind at 13.15 s).
    Not explained: the log has the actors' summaries, not their tracks, so the scene cannot be rebuilt. Offline,
    from rest 15 m back on a straight (`merge_from_rest_0..3`, new), all four phases go in, 2.5-3.0 m clear; the
    turn variants (`merge_turn_from_rest_*`) do not test it: cars beside a 12.5 m bend project ambiguously.
- **Route 8's merge plans crawled because the band through the junction was too narrow, not because of any car
  (13 Nov, replaylog_r8, scripts/replay_problem.py).** After green the merge plans began at 5-6 m/s and ~1 s later
  dipped to 1.6-2.5 m/s mid-horizon (10 m/s asked, the bend allowing ~9), and the gap was lost. Re-solving the
  logged problems offline with the movers, leads, gates, chasers or speed asked for removed changed nothing;
  widening the corridor 0.3 m each side took the same plans to 7-8 m/s (12.7 s: from 1.1 m/s, 3.1 -> 5.7 at 2 s).
  In a junction the band was the lane's width alone, +-1.4 m: with the body 2.04 m (mirrors) and `edge_margin`
  0.15, the car's ends had +-0.23 m, and to keep its front and rear in that through the bend the NMPC slowed.
  Smoothing a 0.1-0.2 m left bump in the path just before the turn (kappa +0.11 then -0.15 within 2 m, where the
  lane's straight joins the junction branch) helped some plans (12.7 s) and not others. The junction band is now
  the lane's width and `JUNCTION_SLACK` 0.4 m either side (map.py). The run is deterministic: replaylog_r8 matched
  leadspeed_r8 plan for plan (41.0 % both).
- **Route 10 (13 Nov, stopped part way; PDM-Lite 100 % in 16 s).** PDM-Lite stops at the stop sign, then goes
  at full throttle once its own box, rolled 2 s along the route, meets no other car's box rolled 2 s from its
  controls; 0.05 to 5 m/s in 0.95 s. Ours, found with scripts/replay_scene.py on logged scenes: (1) oncoming cars by
  the bend read as opposed and became leads coming at the ego, so plans backed off at -1 m/s; (2) the cross-road
  queue, creeping 2-4 m/s and stopping, was predicted 8 s through the junction just ahead of the ego; (3) with
  `gate_buffer` 1 s each crosser shut ~2.7 s, the stream comes every 1.5-2.6 s; (4) a crosser's envelope in path
  coordinates across a slanted crossing spans 5-16 m, so compare boxes per moment instead; (5) with PDM's grown
  boxes the standing ego already touched cars passing 2-3 m ahead: standing still must not count; (6) gaps free
  1.0-1.9 s at the line need PDM's launch (ours modelled 0.5 s late at 0.85 a_drive: 5.6 m in 2 s against 11); (7)
  the NMPC then trailed that drive at 2-3.7 m/s^2 (w_accel, and w_lat growing with v^4 in the bend), losing each gap;
  (8) a 1 m give on yield gates moved with the car each plan and it crept into the stream's lane (fixed). Also: the
  junction slack in map.py's band made the oncoming lane beside it overlap; it now widens only the corridor.
- **PDM-Lite's route 10 tick by tick** (~/b2d_results/pdm_lite/10_NonSignalizedJunctionLeftTurn/steps.csv, 14 Nov).
  It reaches the stop line at 10 m/s, brakes late and rolls 1.3 m past it before a crosser (audi, 36 m off) stops it
  at 4.85 s; being at rest there satisfies RunningStopTest. Then it probes: each time the stop sign's creep asks
  1.2 m/s the car moves 0.02-1.3 m, its rolled box meets a crosser 36 m off (10 m/s, ~3.5 s away) and it brakes
  hard; at rest the hazard clears when that crosser is 20-25 m off. Three crossers (audi, mini, lincoln), ~6.6 s
  stopped, 1.3 m crept in all. When clear (10.45 s) it goes 0.3 -> 10 m/s in 2.0 s (7 m/s^2, peaks 12), the stop
  sign releases at 4.6 m/s, and it takes the left turn at a steady 10 m/s with yaw rate x speed up to 18 m/s^2
  (radius ~5.5 m): turning 1.4 s after launch, square to the new road 2.8 s after, out of the junction at 13.45 s. Our 0.5 g limit
  cannot follow that line at that speed; matching its timing needs the gap judged for a slower turn.
- **In a junction only grip limits the bend now** (14 Nov, the user's call). `LaneSection::junction` (from the map's
  `is_junction`, map.py) goes onto the corridor (`Corridor::junction`); there the speed asked for in bends is
  sqrt(mu g / kappa) (framework.cpp), and cross()/merge()'s judged drives take junction bends at mu g too, not
  `merge_a_lat`. Outside junctions `a_lat_ref` (3) stays. The friction circle (grip.cpp) is the only hard limit;
  w_lat is still a cost (0.05 in cross problems). Offline, tight_turn_j_* (route 8's 12.5 m bend marked a junction):
  top speed in the bend 8.8 -> 10.2-10.4 m/s, out of it 4.3 -> 3.4-3.5 s, peak a_lat 8.3 (mu g 8.8). PDM-Lite's
  18 m/s^2 is still twice what mu 0.9 allows: on route 10's ~5.5 m radius that is about 7 m/s, not its 10.
  A first try keyed "junction" on "no road edges" and the synthetic scenarios (no edges anywhere) took `curve` at
  5.9 m/s^2, 0.31 m off centre: hence the explicit flag. Ignoring the ego at rest in the crossing check was already
  in cross() (a moment counts only once the judged front is 0.2 m on from where it stands).
- **Route 10 with junction bends at mu g (mug_r10, one run): 41.0 %, watchdog, no collision** (35-41 % before).
  The ego came to rest at 16.2 s 8 m past where PDM-Lite waits (its front ~2 m short of where its left turn
  crosses the oncoming lane) and stood there to the end. The oncoming lane carries a car every 1.6-2.6 s at
  10 m/s (16 cars past the conflict point from 17.3 to 45.7 s). Each was predicted (actors.py `_follow_lane`) to
  turn left across the ego's nose until about 10 m off, then straight on; every one went straight. The branch at a
  fork was chosen by yaw 2 m in, where a turn's lane is still nearly straight. One gap was judged clear (29.75 s,
  ahead of 3748) and dropped at the next plan. Now chosen by the heading `BRANCH_LOOK` 8 m along each branch
  against the car's own.
- **Route 10 after the branch fix (14 Nov, one run each).** branch_r10 35.5 %, a stop infraction: the cars from the
  right going straight on are now (rightly) a merge stream into the lane the ego turns into, and merge() backed up
  for its 15 m run-up (route 8's), out of the stop sign's zone; it came back without a valid stop and backed up
  again. Now no backing up for a run-up near a stop sign or with crossers (merge.cpp). noback_r10 29.2 %: no
  reversing, at rest 2.6 m behind PDM-Lite's spot for 60 s; every earlier hold failed with the drive crept up to the
  gate (front 10.5 m on), its box meeting the next car there. From rest near the gate the judged drive now stands
  where it is and then launches, as PDM-Lite (crossing.cpp `drive_from`). standhold_r10 29.2 %: still at rest from
  24 s. What holds it is real: the oncoming lane, which the left turn crosses, carries a car every ~1.6 s at 10 m/s
  (16 m apart, ~1.1 s free at a point); from rest 10 m short of that lane the ego needs ~2.3 s to be across. The
  standing hold also kept the car at its spawn 8 s (35 m back): it now applies only within 12 m of the gate (not
  yet run). Open: how PDM-Lite found a gap (3 crossers, 6.6 s): a sparser flow then, or its 2 s forecast.
- **Route 10, PDM-Lite-style gap acceptance and waiting nearer (14 Nov, one run each, all no collision unless said).**
  - pdmgap_r10 39.8 %: `cross_forecast` 2 s, `cross_buffer` 0, and the ego waits at the furthest point its box stays
    `cross_wait_margin` clear of every crosser (`s_hold`, crossing.cpp): it now waits at the oncoming lane's edge.
    The window counted from now let a hold of 1.4 s ignore a car due at 2.7 s: now from the hold (t_go + 2 s).
  - pdmgap2_r10 39.8 %: 32 plans said go now and none went. Waiting to turn, the wheels had been turned in place
    plan after plan to 0.94 rad (max 0.95); from there the plan backs off while unwinding them (replayed offline:
    0.94 -> 0, -0.4, 0.0, 1.7 m/s every 0.4 s; 0.45 -> 0, 0.8, 2.6, 4.6). The agent now holds the wheels while
    planned at rest and stopped (simlingo_nmpc_agent.py).
  - steerhold_r10 41.0 %: it set off but each start was dropped after 0.2-0.4 s: the car gained 0.48 m/s in 0.4 s
    (jerk limit, drivetrain lag) where the judged launch has ~2.4, and the window, sliding each plan, took in the
    next car. Once set off on a gap the window is now counted from then (`Constraints::cross_go_t`, at least 0.5 s).
  - commit_r10 27.5 %, a collision: went ahead of a car 2.9 s off; mid-lane at 5 m/s the gap read shut, a later hold
    was clear, and it braked to rest in the oncoming lane and was hit. Set off and unable to stop short, it now goes
    on whatever later hold there is.
  - commit2_r10 41.0 %: went at 20.2 s; mid-junction a cross-road car from the right (3715), off its stop sign at
    2-3 m/s, came into the lane the ego turns into just ahead; the cross plan stays behind mergers
    (wait_for_mergers/stay_behind) and braked at -4.6 to rest, nose near the oncoming lane, then waited 47 s.
  - Not yet: the turn was held near 5 m/s. Offline scenarios and other routes not re-run with any of this.
- **Route 10, launching as PDM-Lite (14 Nov, one run each).** PDM-Lite goes from brake 1.0 to throttle 1.0 in one
  tick: 0.05 m/s 0.2 s later, 5.0 m/s 1.15 s after the throttle. Ours ramped (0.81-0.95, then 0.71 when the next plan
  started its jerk-limited ramp again from the measured acceleration): 1.3 s. The agent now gives full throttle
  once a plan from below 0.5 m/s gains 2 m/s in 1 s, until the plan 0.5 s on is within 1 m/s of the speed
  (simlingo_nmpc_agent.py `LAUNCH_*`). The launches now match PDM-Lite's (0.13 m/s at 0.2 s, 4.8 m/s at 1.05 s).
  - launch_r10 27.5 %, a collision: each start was dropped 0.6 s in. `wait_for_mergers` in the cross candidate
    gated the ego 10.65 m on until 7.1 s for a cross-road car at its stop sign (3720, due in the lane at 7-8 s); at
    1.4 m/s off full throttle the plan could not stop short (slack 0.86) and braked. The cross candidate now
    ignores a merger its judged drive is through ahead of (rear 6 m + 1 s x its speed past the merger's entry by
    then; crossing.cpp, `wait_for_mergers(..., clear_of)`).
  - launch2_r10 60.0 %, route 100 % for the first time, one collision: across at 13.55 s; at 16.1 s an oncoming
    car on the new road, its path clipping the ego's lane at the corner 2 s on (behind the ego by then), was a
    "cut-in" lead coming the wrong way; the plan braked to -1 m/s and 3727 (gone ahead of) hit the slowing ego.
    classify.cpp: an opposed car coming into the lane no further on than the ego's front now is circles, not a
    lead (replayed: 6.0 -> 8.3 m/s where it braked).
  - launch3_r10 54.5 %, route 100 %, 3727 again at 16.55 s (no braking now), and 6.6 m outside route lanes. The
    ego was still in the oncoming lane 3 s after its start (PDM-Lite is out of the junction 3.1 s after its own).
    The turn is the slow part: the judged drive caps it at 6.0-6.9 m/s (mu g = 8.8 on a ~5.5 m radius) and the
    plan drives 5.1-5.9 under it; PDM-Lite takes it at 9-10 m/s. The gap was judged clear on the 2 s window
    (PDM-Lite's), so a slower crossing than PDM's meets a car the window ignored. mu 0.9 is our assumption, not
    measured in CARLA; PDM-Lite's 10-18 m/s^2 without a slide says CARLA's grip is higher.
- **The MKZ's grip in CARLA, and route 10 with it (14 Nov).** scripts/identify_grip.py: on Town06's straight, speed
  held, steer stepped and held 1 s (held 2 s the car struck the barriers above 6 m/s; the run steers to the side with
  more lanes and drops any run with a collision), lateral acceleration over the last 0.4 s. It levels off at 18.1
  m/s^2 at 10 m/s (steer 0.8), 19.8 at 12, 20.6 at 14 (sideslip 2-13 deg); a_lat and speed x yaw rate agree. Wheels:
  tire_friction 3.5, lat_stiff_value 20. So mu ~2.0; `mu` is now 1.6 (0.8 of it; was 0.9, assumed). It sets only the
  friction circle and junction bend speeds (braking stays 4.6, bends off junctions a_lat_ref 3).
  - grip_r10, grip2_r10 50.8 %, no collision, both "deviated from the route" at the same spot: into the left turn
    at 7.6 m/s, 3-5 m into the junction and still straight, `lane_path` took the car's own map waypoint, which
    among the overlapping junction lanes from one entry was the right turn's: the path turned right, then straight.
    At 5 m/s SimLingo's line had left the lane by then and the map's turn lane (turn_path) was used. Now
    `Route._lane_at` (map.py): inside a junction, the route's junction lane from the same entry, if within 3 m.
  - Tried and removed: a faster steering rate in junctions (1.2 rad/s, PDM-Lite's into the turn); the plan replayed
    with it was unchanged, the steering rate did not hold it. Also added, not shown to matter: `turn_path` keeping the junction lane it took while the car is in that junction (`in_turn`;
    not exercised in routelane_r10, on_turn stayed False).
  - routelane_r10 60.0 %, route 100 %: turns left now, struck by 3723 (crossed ahead of) 3.15 s after the start at
    6.8-7.0 m/s in the turn. The cap is the speed limit: `scene.v_max` = hero.get_speed_limit() = 30 km/h (8.33)
    here, briefly 50; PDM-Lite reads its own table along the route (team_code/speed_limits/<map>_speed_limits.npy,
    50 km/h here) and aims for 0.72 of it, 10 m/s, through the turn. The plan also dips ~1 m/s under 8.33 in the
    turn (gates; without them it dips to 4.7-5.2).
- **Route 10 with PDM-Lite's speed limits (15 Nov, one run).** `scene.v_max` now comes from PDM-Lite's table of
  the map's limits (team_code/speed_limits/<map>_speed_limits.npy, nearest point within 10 m, else CARLA's sign):
  50 km/h through route 10's junction where CARLA said 30 (the table has only 50/80/100/120). vlimit_r10 60.0 %,
  route 100 %: away at 9.45 s, 9.7 m/s at 11.4 s, then braked to 7.2 at 12.0 s mid-turn and was struck by 3721 (the
  car it was going ahead of). It came up to the corner (kappa 0.19, radius ~5.1 m) at 10.3 m/s where mu 1.6 allows
  ~8.9; every replay of 11.3 s holds a_lat at 15.6 (the friction circle); cold, the plan slows only to 9.0 and runs
  on ahead of 3721 (mover slack 0.19), warm in the car it slowed to 6.2. w_lat 0.05 -> 0.003 changes nothing: grip
  binds, not the cost. PDM-Lite takes this corner at 10 m/s, up to 18 m/s^2, near the 18-20 measured.
- **Route 10's left turn as PDM-Lite drives it: 100 % (15 Nov, pdmturn3_r10, one run).** The cross candidate now:
  - drives and judges PDM-Lite's profile: full throttle up to the limit (since the regression check: v_max is PDM-Lite's
    target where CARLA's sign is lower; at most 64 km/h turning), held through the junction, never above the bend's
    speed (`cross_speed_max`; crossing.cpp `v_top`);
  - bends in junctions and the friction circle of a plan reaching one at `junction_mu` 1.8 (0.9 of the 18.1 m/s^2
    measured at 10 m/s; `mu` 1.6 elsewhere);
  - is solved from that drive, not the last plan (`Problem::seed_v_ref`);
  - may cut the inside of a junction bend by `junction_cut` 0.5 m (lane.cpp), as PDM-Lite's look-ahead steering
    turns in before the arc. Held to the lane, the plan turned in late and slowed to 6.8 m/s at kappa 0.2 (the
    curvature rises 0 -> 0.2 in 4 m: ~1.1 rad/s of steering at 9 m/s against 0.6); with 0.5 m it holds 8.5, ~10 m/s^2,
    and the steering rate no longer binds. pdmturn_r10 (no cut): 7.2-7.9 in the turn, struck by 3723.
  - pdmturn2_r10 (cut, 8.2-8.45 in the turn) lost 0.65 s to a start braked away at 0.47 m/s: the judged drive gave
    the 0.2 s launch delay below 0.5 m/s though the car was rolling, and where the drive stands the plan had no give,
    so a gate held it at its front. The delay is now from a standstill only (v < 0.1, a < 0.5), and moving the plan
    has GIVE. pdmturn3_r10: away at 10.55 s, 7.7-8.1 m/s through the corner, out by ~14.2 s, 100 %.
- **Regression check after the route 10 work (15 Nov).** Offline (build/urban_scenarios) against the last commit
  (f113d23, built in a worktree), then routes 0, 1, 4, 6, 8, 10 once each on the final code:
  - `cross` held to 0.72 of the limit everywhere slowed a car at 10 m/s crossing straight ahead of another into it
    (crossing_yield: contact at 4.1 s). The cap is now for turns in a junction only.
  - `mu` 1.6 off junctions let the offline overtakes and a merge swerve at up to 14.7 m/s^2 and leave the road
    (parked_car_overtake@local, asked_overtake_*@local, merge_into_stream). `mu` is 0.9 again; junction_mu 1.8 in
    junctions carries route 10.
  - Route 4 (construction, one lane each way, CARLA's sign 30 km/h, PDM-Lite's table 50) failed with the table's limit
    in full: an unseen oncoming car was assumed at 50 km/h (more sight than there was; waited for good), and with that
    fixed (`Scene::v_traffic`, CARLA's limit, for unseen cars) the overtake, planned to 70 km/h, was called off half out
    (an oncoming car within its longer check), lost the lane it kept to, followed SimLingo's line down the oncoming lane,
    no longer saw the works as in its way and stopped beside them. `v_max` is now max(CARLA's sign, 0.72 x the table):
    PDM-Lite's 10 m/s where the sign is lower, as before elsewhere.
  - Final code: routes 0, 1, 4, 6, 8, 10 all 100 % (one run each; route 10 also 100 % in pdmturn3_r10). Offline: the
    same scenarios fail as at the last commit (21 of 52 there, mostly solve time, pedestrian_behind_van, parked_car_wait,
    the tight_turn info checks), plus the three new tight_turn_j info checks, plus two solve-time regressions measured
    with the CPU idle: merge_into_stream@local p95 46 -> 60 ms, merge_from_rest_1 38 -> 106 ms (and 223 -> 198 m
    travelled). The cross solve seeded from the judged drive (`seed_v_ref`) is most of the second (52.6 ms without it);
    junction_cut and junction_mu are neither; the first is not found yet (two sessions of uncommitted changes apart).
- **Sweep of 39 types, one route each (15 Nov, b012cdd; scenario_sweep/report.md, videos there).** 28 of 39 at
  100 %, mean 82.2 (highway and yielding types left out). Obstacles 10/11, cut-ins 4/5, junctions 7/12, pedestrians
  3/5, rules-only 4/6. Failures: 103 and 210 (left turn, hit by a car already in the conflict zone; the cross check
  looks at one car), 14 (hit by the fire truck taking priority; passed on 15 Nov earlier, so not repeatable), 19 (no
  gap ever accepted in EnterActorFlow), 136 (off road, out of time; first try hung at 19.4 s like route 8), 39 (63 km/h
  past a stopped queue, cut-in hit us), 73 (open door not in the parked car's box), 63 (pedestrian: "cross: no
  stopping" so it did not brake at the limit), 18 (ran a stop sign on a "cross: clear"), 114 (a stop gate 5.9 m ahead
  never cleared at a green light; gate source not logged), 80 (ControlLoss debris treated as blockers, waited to go
  round). Video time != sim time: frames are fewer than ticks; sim t = video t * run length / video length.
- **Routes 114 and 18 from the sweep fixed (22 Nov, new machine: RTX 5070 Ti, SimLingo on PyTorch 2.7).** One run each.
  - **114 (green light, 0 %) was wheels wound to full lock at a red light, then the watchdog.** The route starts
    half a metre short of a red light; the scenario turns it green only when the car reaches its trigger point,
    about 4-5 m past the stop line, so the car must wait for the light's own cycle (green came at 5 s and at 14.6 s in
    two runs). Each plan crept the half metre to the line (1.2 m/s, at rest again by 1 s), so `at_rest` was false
    on one tick in four, and on those the wheels turned for the left turn ahead, rate-limited, to 0.91 rad in 6 s.
    At green no plan got off the line (0.2 m per plan). Now at rest with a red or amber light within `LIGHT_NEAR`
    (8 m) the wheels stay as they are too: 100 %, wheels under 0.16 rad while waiting (r114_atlight). The first
    try, any plan under 1 m/s at 1 s, broke route 4: its creep forward to peek past the works needs its steering
    (27 %, wheels frozen at 0.2-0.5 rad, regress_stopfix). `--max-stopped 30` fails route 114 whenever the light
    takes longer than 30 s; Bench2Drive's own limit is 180 s (AgentBlockedTest, under 0.1 m/s).
  - **18 (stop infraction, 80 %): a stop counts only with the car's centre within 4 m of the sign's trigger
    area's centre** (RunningStopTest: PROXIMITY_THRESHOLD, the car's own waypoint). The car stopped 4.4 m off, 2 m
    short of our line; our rule (front within 4 m of the line) released it and it drove on. `StopLine.at` is now the
    trigger centre along the route (map.py), and a sign is held only with the car's centre within
    `stop_sign_reach` (3 m) of it; without `at`, the old rule. 100 % (r18_stopreach): stopped at 4.4 m, crept on,
    stopped at 1.8 m, went.
  - Regression (one run each, before the at-light narrowing, which only holds less): 0, 1, 6, 8, 9, 13, 25, 26,
    29, 193 at 100 %; route 4 at 100 % again after it. **Route 10 at 60 % (collision) with and without these
    changes** on this machine (100 % in the sweep): not yet known whether it is the new SimLingo environment or
    run-to-run spread. The plan flips between merge and cross every 0.2 s while inching forward, as on route 210.
  - `build/` was older than b012cdd (no `Scene.v_traffic`: every NMPC run crashed on its first tick); rebuild after
    pulling. ctest's urban.scenarios has 13 failing rows on b012cdd as well (pedestrian_behind_van, parked_car_wait,
    tight_turn_*). `pkill -f "carla-rpc-port=2000[0-9]"` in a shell command matches that shell itself.
- **Seven untried types, one route each (15 Nov, final code).** 100 %: route 2 HazardAtSideLane, 79 HardBreakRoute, 14
  OppositeVehicleTakingPriority, 122 DynamicObjectCrossing, 25 VanillaSignalizedTurnEncounterRedLight. Route 103
  (SignalizedJunctionLeftTurn) 26.9 %: away at green at 12.2 s, 10 m/s and still straight 17 m on, a new crosser
  prediction at 14.55 s (pass:3880) braked it at -4 m/s^2 in the crossing and 3871 struck it at 14.95 s; then stood.
  Route 66 (YieldToEmergencyVehicle) 70 %: completed, yield_emergency_vehicle_infractions (no rule for it yet).

- **How PDM-Lite does route 8** (~/b2d_results/pdm_lite/08_SignalizedJunctionRightTurn: steps.csv each tick,
  video; 100 %, 11.3 s, no infractions). The scenario (signalized_junction_right_turn.py) turns the ego's light
  green 5 s after it passes the trigger (x 2502.3), and starts the flow then: cars come in after +1.75 s, then a
  hole to +5.75 s, then every 1.8-2.1 s (the same in all our runs, 13 m/s, 24-26 m apart, constant velocity).
  PDM-Lite waits at the line, and at green (+4.65 s) goes at full throttle (5-8 m/s^2 from rest), through the bend
  at 9-14 m/s (yaw rate x speed up to 10-18 m/s^2), reaches the stream's lane (~10 m past the line) 2.15 s later at
  11.4 m/s, about 1 s behind the first car after the hole and 1 s ahead of the next, and goes on to 17.9 m/s, so the
  car behind falls back. It never yields to the stream ("no hazard"); it follows the car ahead (19-34 m).
  Ours in the same gap (follow1_r8): waited 2 m further back, started 1.9 s after green, planned the bend at
  `merge_a_lat` 6 (~8.5 m/s), `v_top` 13.9 (stream + 1), and the plan crawled during its hold.
- **The NMPC's horizon is 2 s, and a "before" gate still shut at its end must be stoppable at** (stop_rows adds the
  stopping distance at the last step). A merge gate that opens at 2-2.5 s therefore made every plan come up to
  the entry slowly (pdmtune_r8 at 10 s: plans ending at 2.4-3.5 m/s where 5-6.4 was asked), though the merge
  check judged the gap on rolling through as it opens. Roll-through gates now allow the asked speed's stopping
  distance at the last step. A second cause, from the log: a merger's lead is held 300 m on until it comes in,
  and the centred difference across that drop gave it speed 0, tapering the asked speed to ~4 m/s just as the car
  ahead went in (fixed in lead_profile, not yet run).
- **Route 8's gaps fit only without margin.** The stream is 13 m/s with about 1.9 s between cars. Merging with 3 m
  behind needs 2.8 s at 3 m/s² to 6 m/s, or 2.1 s at 5 m/s² to 7.5 m/s. A to-scale profile clears 1.3 m ahead and
  0.9 m behind. Plain SimLingo enters this stream (100 %, no infractions, twice), though 78.6 m in 11.5 s looks
  over-counted. ActorFlow cars ignore other vehicles until one collides, so the stream will not brake for the car.
- **Constraints can be switched at run time but not added.** The solver has 34 rows a step (850 in all) and 6 slack
  groups; a row is switched by parameters (`mov_on` per slot, `lead_on`, `cap_on`, `floor_on` per step) and an off row
  is a constant -1. A rebuild takes over a minute. So a dynamic constraint system has to change what fills the fixed
  slots. Design: conflicts, a lifecycle, a phase, and one space-time tube a plan
  (https://claude.ai/artifact/5mgXZSJodoQ7Sk3Cf27chh; not implemented).
- **The car can be steered off the road, and nothing stops it** (route 0, run of 30 Oct 01:22, rebuilt offline
  from Town12.xodr and metric_info.json). At t 12.7 s the cut-in car (3697), parked on the left, pulls into the lane
  5 m ahead. No note says "cut-in": it was a mover, so the NMPC kept its circles clear by steering right, to full lock
  (road-wheel -0.95 rad at 2 m/s), up to 3 m off SimLingo's path. Shoulder at t 14.5 s, sidewalk at 17 s (49 deg
  to the lane), where it stood until the watchdog. Nothing held it on the road: the corridor is only the lane band,
  and (1) `Route.lanes` measures the lane edges across the path, so with the path at an angle to the lane, and the
  +-6-sample union, the band grew from [-1.5, 1.4] to [-6.4, 2.9]; (2) the behaviour layer widens the corridor to
  wherever the car is (`lane_corridor`, z0 -+ half), so it follows the car out; (3) road edges, kerbs and sidewalks
  are not in the scene at all. The 2 s run of the same route kept to the lane (0.2 m at most).
- **In CARLA the NMPC plans 2 s ahead in 25 steps, every 200 ms** (20 steps of 50 ms, then 5 of 200 ms; it was
  5 s in 30 steps every 100 ms). On route 0 (30 Oct, on its own core): the step 33 ms p50, 54 ms p95 (from 40 and
  94), 6 of 248 plans failed (from 13 of 396), 139 ms a tick, and the car got furthest yet (53.4 %, stopped by the
  lane band as before). The library's defaults (5 s), used by `sim/urban`, are unchanged.
- **Circles plus a 0.5 m margin cannot pass a row of parked cars beside a 2.9 m lane.** Ego circles r = 1.31 m
  (4.89 × 2.04 m with mirrors), a parked car's 1.28 m, margin 0.5: 3.09 m needed between centres, 2.88 m available.
  The car held still for 99 s (route 0). Decision: parked cars and objects get 0.2 m and no growth with prediction
  time (`static_margin`); the real side gap is then about 0.75 m.
- **"Any overlap with the lane" makes false blockers.** On a slightly wobbling path a van beside the lane tilted
  0.03 rad and grazed the band by 2 cm; the car stopped for good. Decision: a parked car or object blocks only if it
  reaches 0.3 m into the lane (`blocker_overlap`).
- **The lane band must be measured on the lane, with the road's edges, or the corridor follows the car anywhere.**
  `Route.lanes` measured each lane edge across the path and widened every row to the union of +-6 rows; with the
  path at an angle to the lane that made the band 9-15 m (route 0), and the car left the road (below). Now each edge
  is where the path's normal crosses it, the union is taken only between neighbouring lanes (a lane change), and
  `LaneSection.road_lo/road_hi` (the outermost driving lanes' outer edges; shoulder, parking, sidewalk are not road)
  cap the corridor, also where it is widened to the car and round a blocker. Replayed offline on Town12 at the
  moment route 0 left the road: old [-6.4, +8.4], new [+0.1, +4.0] (the lane, to the car's left). In CARLA route 0
  then completed for the first time (100 %, no infractions; band at most 2.8 m, plan within 0.29 m of SimLingo's
  path). `nmpc.lanes` costs 12 ms a plan (was 5), for the neighbour walks.
- **A fast steering-rate limit makes overtakes overshoot.** At 1.5 rad/s the plan steers back faster than the lagged
  plant follows and the car left the road; 1.0 is borderline; 0.6 chosen. CARLA itself has no rate limit, only a
  0.15 s lag, so this is a design value.
- **Solve time depends on the car.** On the MKZ `parked_car_overtake` takes 56–59 ms p95 against 46.8 ms on the
  Model 3; the 50 ms check fails on it alone.
- **The warm start survives a new path every plan** if the old plan is mapped through the world (or the old frame's
  pose in the new one): `set_route` replans the same within 5 cm (tests).

## Running Bench2Drive

- **Where a tick's time goes** (route 0, 30 Oct, `--no-cot --fast`, L4; `timing.jsonl`, `scripts/timing_report.py`):
  248 ms a tick on average, 0.20x real time. SimLingo's preprocessing (`LingoAgent.tick`: JPEG round trip of the
  camera, UKF) takes 65 ms every tick, 26 % of the route; SimLingo's model 240 ms but only once a second (5 %); the
  NMPC's behaviour step 60 ms p50, 136 ms p95 on a plan tick (13 %); the world model's `Actors.detect` 25 ms a plan;
  the scenario tree 25–35 ms (spikes to 550 ms); CARLA's step 30 ms; waiting for the sensors 16 ms. SimLingo also
  rewrites its whole `metric_info.json` every tick, which grows with the route: 5 ms a tick at the start, 60 ms
  after 900 ticks (0.8 MB).
- **SimLingo in its own process and the NMPC in its own thread, each on its own core, took route 0 from 248 to
  150 ms a tick** (0.33x real time; 30 Oct, `expert/simlingo_worker.py`, `expert/cpus.py`). Their results are taken
  a fixed number of ticks later (6 for SimLingo, 1 for the NMPC), so the run does not depend on the machine's speed;
  the loop never waited for SimLingo (0.7 ms at most), and ticks it answered in were no slower than others. On its
  core SimLingo takes 57 ms to preprocess and 229 ms for the model; the NMPC's step 40 ms p50, 94 ms p95 (from 58
  and 135 ms when it shared the loop's CPUs). Three layouts compared: CARLA and the loop on cores 0–1 (150 ms a
  tick); also on the NMPC's core (145 ms, but its solve doubled to 79 ms); unpinned (128 ms, but SimLingo's
  preprocessing doubled to 116 ms, its model went to 295 ms and the solve to 75 ms). The first is the default: the
  only one whose SimLingo and NMPC times would hold at real time. Pinning costs the loop: CARLA's step 30 → 42 ms,
  the scenario tree 25 → 48 ms (median), `Actors.detect` 25 → 36 ms.
- **`run_bench2drive.sh --video` records a route** from two cameras on the car (chase, and from above; the agent
  never sees them) into `videos/<route>_<scenario>.mp4` with the NMPC's log under them (`scripts/make_video.py`).
  CARLA's image clock runs ahead of the route's (by about 1 s on route 0: ticks before the route starts), so the
  evaluator writes the route's start on the image clock to `video/start.txt`.
- **`--video` draws SimLingo's path, the NMPC's path and its plan on both views** when `nmpc.jsonl` has them (the
  agent now logs these and the true pose, for analysis only). `--keep-frames` keeps the frames to remake a video. The
  video runs up to 15 % fast: route 0 lost frames (249 for 29 s), so go by the time in its bar.
- **Real time is out of reach on 4 cores.** With the agent's work off the loop, what is left is CARLA's step
  (42 ms), the sensors (19 ms) and the leaderboard's scenario tree (48 ms), about 110 ms a tick before the world
  model, against 50 ms. SimLingo's restart creep, the DEBUG frames and `metric_info.json` every tick are gone with
  LingoAgent.run_step; the speed the NMPC gets is the speedometer's, no longer rounded to 0.1 m/s.
- **A route takes about ten times its simulated time** with SimLingo `--no-cot --fast` on an L4 (route 0: 42 s
  simulated in 390 s), plus about three minutes of start-up. The first NMPC in a fresh `build/urban_cache` compiles
  the solver for about a minute.
- **An exception in the leaderboard's tick loop is recorded as "Simulation crashed"**, with the route's score so far
  kept; Bench2Drive's merge drops only "Agent crashed" routes. The watchdog uses this.
- **One leaderboard process per route**, so anything served from the agent (the live view) restarts per route.
- **Give `map.get_waypoint` a height.** At z = 0 it returned the wrong lane for 19 % of Town12's road points off junctions
  (roads are 298-380 m up), against 4 % at the road's height. On route 8 this
  put the band on the oncoming lane 2.75 m away, and the NMPC steered the car off the road. Route 8 went from 10 % to 43 %.
  `Frame` now carries the car's z; `Route._waypoint` takes it.
- **Lane keeping (`expertctl.PathIntent`).** SimLingo's line is measured against the map lane from 8 m ahead, not against the
  car's heading, so a bend is not a manoeuvre. Off by over 1 m starts following SimLingo, under 0.5 m ends it. Otherwise the
  path is the lane's centre and the speed is the limit, unless SimLingo drops under 1 m/s within 2 s. Largest offset in
  lane-keeping on routes 0, 1, 8, 10: 0.57 m; a real manoeuvre showed 2.6 m at once (route 1) or 2.7 m (route 8). A turn is
  found the same way only where the lane's branch differs from SimLingo's: on route 10 the lane already follows the left
  turn, so it stays in lane keeping throughout, and that is fine. On route 0 steering RMS fell from 0.060 to 0.019 rad, the
  heading swing from 1.49 to 0.54 deg RMS (6.2 to 1.9 max), and 95th percentile lateral acceleration from 1.36 to 0.37.
- **Repeat runs of a route are mostly the same run.** Thirteen runs of route 0 (seeds 1-6) gave 3 distinct drives: ten ended at
  30.55 s with the same steering and failed plans (the same to 2-3 figures), two at 28.05 s and one at 27.65 s. They
  match up to 12 s. The seed made no difference: seed 2 gave 27.65 s once and 30.55 s once. Which drive a run gets is not
  known. A count of passes on repeats says little, so vary something that matters, not just `--seed`.
- **The last field of an actor in `nmpc.jsonl`'s scene is metres predicted over 5 s, not a speed** (`simlingo_nmpc_agent.py:383`).
  Divide by 5 for m/s: 65 is 13 m/s. Read as km/h it misled the analysis of routes 0, 1, 8 and 10.
- **The move to `nmpc/` and `middle_layer/` changed no behaviour** (10 Nov, checked on the uncommitted rework): routes 0 and 1
  (`--no-cot --fast`, seed 1, one try each) both scored 100 with route 100 % and penalty 1.00, at 0.30x real time
  (`results/bench2drive/rework-check`). `urban_scenarios` matches HEAD (5e09e77) exactly, including its four failures:
  `parked_car_overtake` (solve time p95; `@local` off the road at t = 4.65 s) and `parked_car_wait` (both variants stall at
  s = 43.9 m). These fail before the rework too, so `ctest` is red without a regression.
- **SimLingo asking to go round decides the overtake at once** (10 Nov; `Scene::asks_change`, `PathIntent::asks`,
  `Constraints::build`, `Planner::step`). SimLingo's line more than 0.6 m off the lane (`PathIntent::ask`) with a
  blocker in range: the borrow on that side is driven now if the clear check passes (`Result::go`), else the car stops
  where it is (`view_stop_decel` 3 m/s² after `view_stop_delay` 0.5 s) and holds there while the blocker is in range, to
  see past it and have room to pull out. Offline (`asked_overtake_stop`) it stops 30 m back and goes once the oncoming car
  is past; `parked_car_wait` without the ask still stalls (the wait point at b_lo - 4 m is too close to pull out: the
  blocker's edge starts 5 m before it, so `borrow_left` needs slack 1.7). Without the delay a stop judged at 3 m/s² from
  the first instant asked for 6, which the MKZ's brake under 6.5 m/s turned into 20 (todo 2b).
- **CARLA's compass reads NaN now and then.** `Odometry.update` took it as is, carried SimLingo's held path to NaN, and
  `map.get_waypoint` on it raised "distance > 0.0", crashing the agent (route 4). Now a NaN reading turns nothing.
- **A measured acceleration outside [a_min, a_max] makes every plan infeasible**, so the agent clamps it before the NMPC
  (after the 20 m/s² brake, route 4 failed every plan at rest).
- **Where SimLingo's path changes into an oncoming lane, `overtake()` offered no way round** (route 4): the band takes
  both lanes in, so no lane lies beyond it, `overtake` returned before its clear check, and nothing ever judged the
  oncoming traffic. The oncoming part of the band now counts as the lane to go into (`min_borrow_width` 2.5 m).
- **Route 4 with all of the above (one run): 19.7 %, at rest 30 s.** Asked at 7.0 s with the cones 20.6 m ahead, the car
  stopped there and waited: 136 plans "oncoming traffic", 15 "left lane seen only 70 m". The flow comes at 8 m/s, a car
  every 65-100 m; sight past the cones swings 8-70 m as the oncoming cars hide it. From rest 20 m back the pass is long
  enough that no gap passed with `oncoming_gap` 20 m and an unseen car assumed at the limit at the edge of sight.
  Stopping further back did not buy sight here (it is capped by the oncoming cars and the 70 m reach), but did lengthen
  the pass. Plain SimLingo finishes route 4.
- **Route 4's clear check cannot pass from where the car stops** (asked-overtake's log, analysed 12 Nov). From rest
  20.5 m short of the cones the pass is 41.5 m (to `b_hi + 10`), 5.9 s at the 8.3 m/s limit. A seen car at 8 m/s must
  then be 114 m off, and the unseen-car rule needs 113 m of sight; sight never exceeds 70 m and the flow's cars appear
  100 m ahead. The flow's gaps were 40, 41, 66 and 113 m. In the 113 m gap the seen-car check did pass (15 plans,
  26.15-28.95 s); the sight rule alone held the car, and the watchdog ended the run at 37.55 s.
- **Backing up and peeking, and overtakes 20 km/h over the limit** (12 Nov; results/bench2drive/peek_r4 to peek4_r4,
  offline `peek_to_see`). Stopped to see with the lane to go into not seen far enough, the planner asks the agent to
  back up (`Decision.reverse`, `reverse_delta`: the NMPC plans forwards only; up to `peek_back` 12 m, steered along
  the lane, `peek_rear_gap` from anything behind), then base comes forward `peek_run` 8 m at 2 m/s over to that side
  of the lane (`peek_over` 0.3 m past its edge, margins included) and waits; meanwhile and on the way round after it
  the agent plans on the lane's path (`Decision.keep_lane`). The way round goes up to `overtake_over_limit` over the
  limit, judged at that speed, back in lane further on (`done`, `back_by` scale with it; the line back is a ramp).
  What route 4 showed, one run each:
  - The peek works: sight with the oncoming lane empty went from 70 m to a steady 104-106 m (0.55 m left of where
    it stopped, 3.6 m further back). It does not go beyond about 106 m from 20 or from 24 m back, so the sign is no
    longer what limits it; what does is not known. The flow's cars appear 102-103 m ahead.
  - Route 4 still fails (19.7-25.8 %): from there the pass needs about 117 m of sight (51 m to `done` in 5.1 s, the
    20 m gap, an unseen car at the limit). The extra 20 km/h buys little: from rest 25 m back 96 m against 100 m,
    because the car is back in its lane further on at the higher speed.
  - Over 8 m forward at 2 m/s the car moves over 0.4-0.5 m; over 4 m, 0.15 m. With an oncoming car alongside the
    edged-out car the movers' slack is 0.3-0.4 (the circles), and a plan made then steers back.
  - A way round withdrawn half way out (the sight read 106, then 92 and 80 as the car turned) left the car askew, and
    backing straight from 0.26 rad off took it 2 m across into the oncoming lane: going round from a peek the sight
    judged at the start stands (seen traffic still holds it), and backing up is steered along the lane.
  - **With 5 m kept to oncoming traffic, not 20, route 4 finishes** (gap5_r4, one run: 100 %, 37.8 s, no collision;
    the agent's `oncoming_gap`, ONCOMING_GAP to change it; the core's default stays 20). Clear at 26.75 s with 104 m
    seen and the next car 102 m off, just appearing; out at up to 13.1 m/s. Coming back the car was still 0.9 m into
    the oncoming lane with that car 17 m ahead, and in its lane with it 6 m ahead: about 0.3 s to spare, back at
    0.3 rad to the lane at 12.5 m/s. Whether the oncoming car braked is not known.
  - **Route 6 with all of this (gap5_r6, one run): 36.9 % as before, and now a collision** (driving score 22.1).
    The three accident cars stand in a row 6-10 m apart: only the front one counts as parked (a blocker); the
    police car and the middle one have a vehicle within 10 m ahead, so they are waiting in traffic (`_parked`), leads.
    A car stood 10 m behind the ego, so there was no backing up, and the peek's 8 m forward took the car to 3 m behind
    the police car (the lead's gap; the peek's own limit is measured to the blocker, 16 m further on). Clear at
    25.75 s, the way round had the police car as a lead 3 m ahead: 0.6 m in 10 s, turned out 0.25 rad, withdrawn for
    oncoming traffic at 35.35 s. From 36.75 s the car stood 1.2 m left of the lane's middle at 0.33 rad, its nose
    about 1.4 m into the oncoming lane; oncoming cars stopped before it and one touched it at about 65 s.
  - **Three fixes after that run, then route 6 100 % (46.1 s, no infraction) and route 4 100 % again (37.9 s)**
    (fix3_r6, fix3_r4, one run each). (a) `_parked`: a vehicle ahead holds a car up only if it is not itself parked,
    so the row of accident cars is three blockers. (b) The peek stays `peek_min_gap` from leads too and comes forward
    no further than it backed up; `peek_rear_gap` 1.5 m. (c) Stopped to see with its body out of the lane, the car
    backs up along the lane, or with no room behind comes forward `peek_run` to straighten (not seen in a run). On
    route 6 a car was closing from behind: no backing up, no creep, a wait 13 m behind the police car from 9 to
    35 s, then round all three. Route 4's return was as tight as before (1.4 m over with the next car 17 m ahead).
  - At 50 km/h past a blocker "base" cannot stop behind it and took its 100 iterations (100 ms): it is not solved
    then (`Candidate::hopeless`).
- **Braking limit -4.6 m/s²** (`NmpcOptions::a_min`, and the agent; 10 Nov, from -7). `dilemma_decel` follows it to 4.6.
  Offline the solves got faster (`parked_car_overtake` p95 56 -> 42-46 ms, now within 50), but `pedestrian_behind_van`
  can no longer stop in a straight line: a pedestrian stepping out 17 m ahead at 10.9 m/s needs about 5 m/s² with the
  lag. The plan swerves left and stops 0.19 m short (0.94 m at -7). It then sat at rest for good: at rest, angled
  (e 0.57, heading 0.08), its front corner was 0.12 m past the corridor, so the plan's first step broke it and standing
  still was cheapest. At rest the corridor round the car now takes in its corners at its heading and the edge margin
  (`lane_corridor`); in motion that widening, redone each plan round where the car had got to, carried the swerve off
  the road, so it is at rest only. Routes 0 and 1 at -4.6: 100 each (one run).
