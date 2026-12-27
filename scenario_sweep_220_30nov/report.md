# Full sweep, 30 Nov: simlingo_nmpc on all 220 Bench2Drive routes

Run 30 Nov 2026, 14:17–23:54 (9 h 37 min), one try per route, on commit `dbb6732` (clean working tree, core rebuilt
from it). Settings:

```
scripts/run_bench2drive.sh --agent simlingo_nmpc --routes <r> --tries 1 --no-cot --fast --video --max-time 150
# watchdog: 30 s at rest or 150 s of simulation time; 10 min wall cap per route
```

Rerun: `bash scenario_sweep_220_30nov/run_all.sh` (skips routes with a result). Rebuild the data:
`python3 tools/collect.py` (runs.json), `python3 tools/classify.py` (causes.json), `python3 tools/official.py`
(official.json). Videos of 219 routes are in `videos/` (route 152 hung and has none).

## Summary

Scored by Bench2Drive's rule (`tools/merge_route_json.py`): a route succeeds only when it is Completed or Perfect with
no infraction other than `min_speed_infractions`; a route with no result counts 0.

| | 30 Nov sweep | 25 Nov sweep | 30 Nov latest-run estimate |
|---|---|---|---|
| Driving score | **88.8** | 81.4 | 94.8 |
| Success rate | **76.8 %** (169) | 65.5 % (144) | 87.3 % (192) |
| Mean route completion | 92.7 % | 89.1 % | — |

- **Against the 25 Nov sweep: +7.4 DS, +25 routes.** 43 routes pass now that failed then, 18 fail now that passed
  then. 18 of the 44 types pass all five routes (9 on 25 Nov).
- **Against the latest-run estimate of 30 Nov (87.3 %): 23 routes fewer.** That estimate took each route's latest
  run, and failing routes were rerun after fixes until they passed, so it was biased upward; routes nobody reran kept
  their pass. 24 of the 51 failures here passed in their latest earlier run, many of them on the same code earlier
  the same day (1, 3, 47, 62, 198, 200, 216 passed on 30 Nov between 02:00 and 04:00). A single run of a route is weak
  evidence; this sweep is the unbiased number for this commit.
- **The targets (DS ≥ 94, success ≥ 90 %) are not met** on a clean full sweep.

## Failures by cause (51)

| Cause | Routes | n |
|---|---|---|
| Collision with a vehicle while lane-following or merging | 1, 13, 73, 74, 85, 86, 155, 162, 164, 196, 215 | 11 |
| Collision after a forced commit at a junction, or crossing | 88, 105, 111, 198, 216 | 5 |
| Collision, cause not found in the log (impact not detected) | 67, 135 | 2 |
| Collision with a pedestrian | 147 | 1 |
| Collision with the layout (cones, kerb) | 10, 30, 31, 161 | 4 |
| Waiting for good behind a blocker, oncoming traffic never clears | 70, 160, 172, 174, 177, 178, 200 | 7 |
| Stuck at a junction with "clear" decisions (car would not go) | 47, 62, 109 | 3 |
| Stuck after a merge decision ("merge: clear") | 3, 171 | 2 |
| No gap found, out of time (150 s) | 19, 197 | 2 |
| Stuck at the start, no planner note | 7 | 1 |
| Junction blocked / cannot proceed | 49, 103 | 2 |
| Wrong branch at a highway exit or merge (`route_dev`) | 94, 95, 130, 136, 138, 140, 184, 189 | 8 |
| Red light | 59 | 1 |
| Outside route lanes | 78 | 1 |
| Hung, no result | 152 | 1 |

Main points:

- **Collisions are the largest group (23).** Most are on a merge or lane-follow plan, not after a forced commit.
- **`route_dev` costs 8 routes that are otherwise scored 100** (94, 95, 130, 136, 138, 140): the car takes the wrong
  branch at a highway exit, while merging ahead of traffic above the limit. 184 and 189 leave the route mid-way.
- **ConstructionObstacle is 0/5** (2/5 on 25 Nov): two cone hits (30, 31), one cone hit after a merge (161), one
  vehicle hit (155), one wait for good (160). The type passed 3/5 in single reruns before; worth a look as a real
  regression rather than variance.
- **Waiting for good behind a blocker (7)**: the two-way routes, where Bench2Drive's scripted oncoming flow does not
  leave a gap unless the oncoming cars are assumed to brake.

## Per type

| Type | Pass (30 Nov) | Pass (25 Nov) | DS | Failing routes |
|---|---|---|---|---|
| ConstructionObstacle | 0/5 | 2/5 | 40.9 | 30, 31, 155, 160, 161 |
| AccidentTwoWays | 2/5 | 1/5 | 63.0 | 70, 172, 174 |
| NonSignalizedJunctionRightTurn | 2/5 | 4/5 | 65.2 | 13, 85, 86 |
| MergerIntoSlowTrafficV2 | 2/5 | 3/5 | 70.6 | 135, 184, 189 |
| VehicleOpensDoorTwoWays | 2/5 | 4/5 | 73.6 | 73, 74, 178 |
| HazardAtSideLane | 2/5 | 4/5 | 75.3 | 3, 164, 171 |
| BlockedIntersection | 3/5 | 2/5 | 69.8 | 49, 200 |
| NonSignalizedJunctionLeftTurnEnterFlow | 3/5 | 1/5 | 73.9 | 215, 216 |
| SignalizedJunctionRightTurn | 3/5 | 5/5 | 76.1 | 196, 197 |
| SignalizedJunctionLeftTurn | 3/5 | 2/5 | 78.9 | 103, 105 |
| ParkingExit | 3/5 | 4/5 | 79.9 | 7, 78 |
| NonSignalizedJunctionLeftTurn | 3/5 | 3/5 | 80.1 | 10, 198 |
| EnterActorFlow | 3/5 | 3/5 | 82.0 | 19, 111 |
| MergerIntoSlowTraffic | 3/5 | 3/5 | 100.0 | 94, 95 |
| HighwayExit | 3/5 | 2/5 | 100.0 | 130, 140 |
| InterurbanActorFlow | 3/5 | 2/5 | 100.0 | 136, 138 |
| HardBreakRoute | 4/5 | 3/5 | 80.0 | 152 |
| ParkedObstacle | 4/5 | 5/5 | 84.5 | 1 |
| VehicleTurningRoute | 4/5 | 0/5 | 86.8 | 88 |
| VanillaNonSignalizedTurnEncounterStopsign | 4/5 | 4/5 | 86.8 | 62 |
| VehicleTurningRoutePedestrian | 4/5 | 3/5 | 88.0 | 109 |
| DynamicObjectCrossing | 4/5 | 3/5 | 90.0 | 147 |
| OppositeVehicleTakingPriority | 4/5 | 2/5 | 90.9 | 47 |
| Accident | 4/5 | 4/5 | 92.0 | 162 |
| YieldToEmergencyVehicle | 4/5 | 4/5 | 92.0 | 67 |
| ParkedObstacleTwoWays | 4/5 | 2/5 | 92.5 | 177 |
| VanillaSignalizedTurnEncounterRedLight | 4/5 | 1/5 | 94.0 | 59 |
| ParkingCutIn | 5/5 | 5/5 | 100.0 |  |
| ConstructionObstacleTwoWays | 5/5 | 2/5 | 100.0 |  |
| OppositeVehicleRunningRedLight | 5/5 | 2/5 | 100.0 |  |
| HighwayCutIn | 5/5 | 5/5 | 100.0 |  |
| VanillaNonSignalizedTurn | 5/5 | 5/5 | 100.0 |  |
| StaticCutIn | 5/5 | 4/5 | 100.0 |  |
| InvadingTurn | 5/5 | 5/5 | 100.0 |  |
| CrossingBicycleFlow | 5/5 | 4/5 | 100.0 |  |
| ParkingCrossingPedestrian | 5/5 | 3/5 | 100.0 |  |
| HazardAtSideLaneTwoWays | 5/5 | 3/5 | 100.0 |  |
| ControlLoss | 5/5 | 5/5 | 100.0 |  |
| PedestrianCrossing | 5/5 | 5/5 | 100.0 |  |
| VanillaSignalizedTurnEncounterGreenLight | 5/5 | 3/5 | 100.0 |  |
| SequentialLaneChange | 5/5 | 4/5 | 100.0 |  |
| InterurbanAdvancedActorFlow | 5/5 | 4/5 | 100.0 |  |
| T_Junction | 5/5 | 4/5 | 100.0 |  |
| SignalizedJunctionLeftTurnEnterFlow | 5/5 | 5/5 | 100.0 |  |

## All failing routes


| Route | Type | Score | Route % | Result | Infractions | Cause (tools/classify.py) |
|---|---|---|---|---|---|---|
| 1 | ParkedObstacle | 22.7 | 37.9 | watchdog: ego at rest for 30 s | collisions_vehicle | collision (vehicle) on base |
| 3 | HazardAtSideLane | 42.1 | 42.1 | watchdog: ego at rest for 30 s | — | stuck: merge: clear |
| 7 | ParkingExit | 6.1 | 6.1 | watchdog: ego at rest for 30 s | — | stuck: no note |
| 10 | NonSignalizedJunctionLeftTurn | 40.4 | 65.9 | watchdog: ego at rest for 30 s | collisions_layout, outside_route_lanes | collision (layout) on merge |
| 13 | NonSignalizedJunctionRightTurn | 55.4 | 100 | Completed | collisions_vehicle, outside_route_lanes | collision (vehicle) on merge |
| 19 | EnterActorFlow | 49.9 | 49.9 | watchdog: route over 150 s of simulation time | — | stuck: merge: no gap clear (out of time) |
| 30 | ConstructionObstacle | 65.0 | 100 | Completed | collisions_layout | collision (layout) on base |
| 31 | ConstructionObstacle | 65.0 | 100 | Completed | collisions_layout | collision (layout) on base |
| 47 | OppositeVehicleTakingPriority | 54.7 | 54.7 | watchdog: ego at rest for 30 s | — | stuck: cross: clear |
| 49 | BlockedIntersection | 0.0 | 0.0 | Failed - Agent got blocked | vehicle_blocked | vehicle_blocked |
| 59 | VanillaSignalizedTurnEncounterRedLight | 70.0 | 100 | Completed | red_light | red_light |
| 62 | VanillaNonSignalizedTurnEncounterStopsign | 33.8 | 33.8 | watchdog: ego at rest for 30 s | — | stuck: cross: clear |
| 67 | YieldToEmergencyVehicle | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on ? |
| 70 | AccidentTwoWays | 32.4 | 32.4 | watchdog: ego at rest for 30 s | — | stuck: peek: |
| 73 | VehicleOpensDoorTwoWays | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on base |
| 74 | VehicleOpensDoorTwoWays | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on base |
| 78 | ParkingExit | 93.5 | 100 | Completed | outside_route_lanes | outside_route_lanes |
| 85 | NonSignalizedJunctionRightTurn | 34.5 | 60.2 | watchdog: ego at rest for 30 s | collisions_vehicle, outside_route_lanes | collision (vehicle) on merge |
| 86 | NonSignalizedJunctionRightTurn | 36.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on merge |
| 88 | VehicleTurningRoute | 33.8 | 56.4 | watchdog: ego at rest for 30 s | collisions_vehicle | collision (vehicle) on cross after forced commit |
| 94 | MergerIntoSlowTraffic | 100.0 | 100.0 | Completed | route_dev | route_dev |
| 95 | MergerIntoSlowTraffic | 100.0 | 100.0 | Completed | route_dev | route_dev |
| 103 | SignalizedJunctionLeftTurn | 34.4 | 34.4 | watchdog: ego at rest for 30 s | — | stuck: cross: no gap clear |
| 105 | SignalizedJunctionLeftTurn | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on cross after forced commit |
| 109 | VehicleTurningRoutePedestrian | 40.0 | 40.0 | watchdog: ego at rest for 30 s | — | stuck: cross: clear |
| 111 | EnterActorFlow | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on cross |
| 130 | HighwayExit | 100.0 | 100.0 | Completed | route_dev | route_dev |
| 135 | MergerIntoSlowTrafficV2 | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on ? |
| 136 | InterurbanActorFlow | 100.0 | 100.0 | Completed | route_dev | route_dev |
| 138 | InterurbanActorFlow | 100.0 | 100.0 | Completed | route_dev | route_dev |
| 140 | HighwayExit | 100.0 | 100.0 | Completed | route_dev | route_dev |
| 147 | DynamicObjectCrossing | 50.0 | 100 | Completed | collisions_pedestrian | collision (pedestrian) on base |
| 152 | HardBreakRoute | 0 | 0 | no result | — | no log (hang or crash) |
| 155 | ConstructionObstacle | 20.0 | 33.4 | watchdog: ego at rest for 30 s | collisions_vehicle | collision (vehicle) on base |
| 160 | ConstructionObstacle | 32.4 | 32.4 | watchdog: ego at rest for 30 s | — | stuck: peek: |
| 161 | ConstructionObstacle | 22.0 | 33.9 | watchdog: ego at rest for 30 s | collisions_layout | collision (layout) on merge |
| 162 | Accident | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on base |
| 164 | HazardAtSideLane | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on base |
| 171 | HazardAtSideLane | 74.6 | 74.6 | watchdog: ego at rest for 30 s | — | stuck: merge: clear |
| 172 | AccidentTwoWays | 50.5 | 50.5 | watchdog: ego at rest for 30 s | — | stuck: blocker: oncoming traffic |
| 174 | AccidentTwoWays | 32.3 | 32.3 | watchdog: ego at rest for 30 s | — | stuck: blocker: oncoming traffic |
| 177 | ParkedObstacleTwoWays | 62.7 | 62.7 | watchdog: ego at rest for 30 s | — | stuck: blocker: oncoming traffic |
| 178 | VehicleOpensDoorTwoWays | 48.0 | 48.0 | watchdog: ego at rest for 30 s | — | stuck: blocker: oncoming traffic |
| 184 | MergerIntoSlowTrafficV2 | 46.8 | 46.8 | Failed - Agent deviated from the route | route_dev | route_dev |
| 189 | MergerIntoSlowTrafficV2 | 46.2 | 46.2 | Failed - Agent deviated from the route | route_dev | route_dev |
| 196 | SignalizedJunctionRightTurn | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on merge |
| 197 | SignalizedJunctionRightTurn | 20.7 | 20.7 | watchdog: route over 150 s of simulation time | — | stuck: merge: no gap clear (out of time) |
| 198 | NonSignalizedJunctionLeftTurn | 60.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on cross after forced commit |
| 200 | BlockedIntersection | 49.0 | 49.0 | watchdog: ego at rest for 30 s | — | stuck: blocker: oncoming traffic |
| 215 | NonSignalizedJunctionLeftTurnEnterFlow | 33.6 | 55.9 | watchdog: ego at rest for 30 s | collisions_vehicle | collision (vehicle) on merge |
| 216 | NonSignalizedJunctionLeftTurnEnterFlow | 36.0 | 100 | Completed | collisions_vehicle | collision (vehicle) on base after forced commit |
