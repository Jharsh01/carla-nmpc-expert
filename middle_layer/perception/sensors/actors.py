"""Other road users as a perception stack would report them: detected only when visible, tracked over time, and
predicted from what was seen.

What is read from CARLA, and what a perception stack would have in its place:

    actor boxes (pose, size, class)       3D detection: only for actors within range and in line of sight from the
                                          lidar's position (ray casts to the box's centre and corners)
    velocities, accelerations             not read: estimated by the tracker from the boxes over the last half second
    vehicle lights (hazards)              a camera's view of the indicators
    the map                               an HD map (or online mapping), for lane-following prediction

Not read at all: other actors' controls, their routes or Traffic Manager targets, scenario triggers, actors out of
sight (an actor seen recently is kept, coasting on its last estimate, for `keep` seconds, as a tracker would).
"""
import math

import numpy as np

from expert import frames
from middle_layer.perception.sensors.map import lane_key

HORIZON, STEP = 5.0, 0.25  # [s] of each predicted trajectory
# A vehicle going along its lane is predicted further: the stream at a junction (Bench2Drive route 8, 13 m/s) was a
# merger only 3.5 s before it came in, when the ego, rolling up at 5 m/s, could no longer time its arrival to a gap,
# and stopped. Beyond the NMPC's own horizon (5 s) only the merge's check and the classes read it.
LANE_HORIZON = 8.0  # [s]
# At a fork the branch is chosen by its heading this far on [m] (_follow_lane)
BRANCH_LOOK = 8.0
# Bench2Drive spawns the parked cars along the route as static.prop.mesh actors with car meshes
# (leaderboard/scenarios/route_scenario.py, spawn_parked_vehicles), whose bounding boxes CARLA gets wrong (a 5 m
# Charger reports 3.0 x 3.9 m; on Town12 they came out 2.0 x 4.3 m, a car turned sideways): taken as parked cars of
# this size, along the actor's heading, as a detector would report them
EMERGENCY_TYPES = ("firetruck", "ambulance", "police")  # in the blueprint id
EV_MOVING = 2.0  # [m/s] an emergency vehicle slower than this is not yielded to
PARKED_CAR = (4.8, 2.0)  # length, width [m]
CENTRED = 0.35  # a car at rest no further than this from its lane's centre line, no hazard lights, is in traffic [m]
# how far a prop's mesh stands out of its bounding box [m]: static.prop.trafficwarning's board faces the road 0.63 m
# outside it (measured on a probe server, 25 Dec; route 155 ran into it, route 161 never saw it)
# a vehicle at rest this long [s], its centre no more than WAIT_AHEAD ahead of the car's and within WAIT_REACH of it
# sideways [m]: waiting on the car (scene_actors)
WAIT_STILL, WAIT_AHEAD, WAIT_REACH = 3.0, 1.0, 4.0
BIKE_PARKED = 8.0  # [s] at rest this long, nothing ahead holding it up: a bike there for good
PROP_OVERHANG = {"static.prop.trafficwarning": 0.65}
WRONG_WAY_PARKED = True  # a vehicle at rest facing against its lane is parked (route 177)
WRONG_WAY_STILL = 2.0  # [s] at rest this long
WRONG_WAY_DEG = 40.0  # [deg] within this of facing straight against the lane
DRIVE_OVER_HEIGHT = 0.12  # an object lower than this is driven over (the MKZ's ground clearance is about 0.14 m) [m]
# A car intends to use a lane if it is in it, is predicted in it, reaches into it or is moving into it:
INTENT_SAMPLES = 4  # steps between the predicted points looked up on the map
INTENT_REACH = 0.3  # its body this far over a lane's edge is in that lane [m]
INTENT_DRIFT = 0.3  # sideways speed across its lane that means something (the tracker's noise is under it) [m/s]
INTENT_AHEAD = 3.0  # how far ahead a sideways motion is carried on [s]
INTENT_ALIGNED = 35.0  # further than this off its lane's direction a car is crossing, not going along it [deg]
# A car with a stop sign ahead on its lane, before the junction, that is slow or braking and can stop at it without
# braking hard, is predicted to stop there, as the ego does; once it has been at rest near it, it goes on as predicted
# along its lane. Bench2Drive route 10 (a junction with a stop sign on every approach): the cars queued on the cross
# road crept forward at 2-4 m/s and stopped, again and again, and each creep, predicted 8 s on at that speed, took
# them across the junction just ahead of the ego, which waited for good. PDM-Lite, predicting 2 s from the cars'
# controls, saw them brake. The scenario's stream there (10 m/s, never slowing) is not slow: it stays predicted on.
STOP_SPEED = 5.0  # [m/s]
STOP_DECEL = 3.0  # the most it is expected to brake for the sign [m/s^2]
STOP_REACH = 30.0  # stop signs looked for this far ahead on its lane [m]
STOP_DONE = 4.0  # at rest this near its stop sign, it has stopped there [m]
STOP_MEMORY = 20.0  # and goes on for this long after [s]
# A car turning (its yaw rate, from the tracker's headings, over YAW_RATE_MIN) whose turn its lane's prediction does not
# follow (the lane's heading TURN_CHECK on more than TURN_OFF from where its turn takes it) is predicted on its turn
# instead: its yaw rate fading with time constant TURN_TAU, at its speed. Bench2Drive route 103 (pdmgap r103_base): an
# oncoming car turning left across the ego's lane in the junction stayed predicted straight down its lane (the branch
# by its heading, and in the junction the nearest lane), the ego went on at 9 m/s and met it head on. PDM-Lite rolls
# other cars on with a bicycle model from their steering; a perception stack has their yaw rate instead.
YAW_RATE_MIN = 0.1  # [rad/s]
TURN_CHECK = 1.0  # [s]
TURN_OFF = 0.15  # [rad]
TURN_TAU = 1.5  # [s]
# A car coming up to a fork whose other branch comes out of the junction in a lane the ego's path takes is also
# predicted down that branch (a second actor, id -id): routes 12, 216, 219 (25 Dec), left turns into a road, the oncoming
# car the ego went across ahead of, predicted straight on by its heading, turned right into that road at 8-10 m/s with
# no slowing and struck the ego. Only a branch into the ego's own lanes: one across its nose was predicted for every
# oncoming car before (mug_r10) and route 10's gaps all shut.
JOIN_BRANCHES = False  # off (26 Dec): with a steady oncoming stream each car turning in was waited out and routes 11, 45 stood (dev13, dev14); route 12 still struck
LIGHT_REACH = 10.0  # [m] a light this near ahead on its lane holds a vehicle at rest there
ACCEL_PREDICT = True  # a vehicle speeding up is predicted to go on speeding up (routes 85, 86, 88)
ACCEL_MIN = 0.5  # [m/s^2] from this
ACCEL_MAX = 3.0  # [m/s^2] at most this
ACCEL_V_CAP = 13.9  # [m/s] up to this (50 km/h, a town's limit)
JOIN_PAST = 3  # waypoints (2 m apart) past the junction where the branch is matched to the ego's lanes


class Track:
    def __init__(self, actor_id, kind):
        self.id = actor_id
        self.kind = kind  # "vehicle", "bike", "walker", "object"
        self.history = []  # (t, x, y, psi) in the library's frame
        self.last_seen = -math.inf
        self.still_since = None  # when it last came to rest
        self.parked_at = None  # still_since when it was found parked: parked until it moves
        self.stopped_at_sign = -math.inf  # when it was last at rest at the stop sign ahead of it (STOP_DONE)
        self.length = self.width = 0.0
        self.mesh_car = False  # a parked car spawned as a static mesh (PARKED_CAR)
        self.moved = False  # seen moving (a bike: one at rest since first seen waits for its scenario to start it)
        self.emergency = False  # an emergency vehicle (CARLA's special_type): yielded to (YieldToEmergencyVehicle)

    def add(self, t, x, y, psi):
        self.history.append((t, x, y, psi))
        self.history = [h for h in self.history if h[0] >= t - 1.0]
        v = self.speed()
        if v < 0.3:
            self.still_since = t if self.still_since is None else self.still_since
        else:
            self.still_since = None
            self.moved = True

    def velocity(self):
        """(vx, vy) from a straight-line fit to the last half second of positions; as CARLA reports it until there are
        three (a car just come into sight at 17 m/s was taken as standing: route 19, 29 Nov, judged clear to go ahead of
        it at the on-ramp, and struck)."""
        h = [p for p in self.history if p[0] >= self.history[-1][0] - 0.5]
        if len(h) < 3:
            return self._reported_velocity()
        t = np.array([p[0] for p in h])
        t = t - t.mean()
        if np.allclose(t, 0.0):
            return 0.0, 0.0
        vx = float(np.dot(t, [p[1] for p in h]) / np.dot(t, t))
        vy = float(np.dot(t, [p[2] for p in h]) / np.dot(t, t))
        return vx, vy

    def _reported_velocity(self):
        actor = getattr(self, "actor", None)
        if actor is None:
            return 0.0, 0.0
        try:
            v = actor.get_velocity()
            return frames.from_carla_xy(float(v.x), float(v.y))
        except Exception:  # gone, or not a CARLA actor
            return 0.0, 0.0

    def speed(self):
        return math.hypot(*self.velocity())

    def yaw_rate(self):
        """[rad/s] from a straight-line fit to the last half second of headings; zero until there are three."""
        h = [p for p in self.history if p[0] >= self.history[-1][0] - 0.5]
        if len(h) < 3:
            return 0.0
        t = np.array([p[0] for p in h])
        t = t - t.mean()
        if np.allclose(t, 0.0):
            return 0.0
        psi = np.unwrap([p[3] for p in h])
        return float(np.dot(t, psi) / np.dot(t, t))

    def accel(self):
        """Along its heading, from the speeds of the first and second halves of the last second; 0 if too short."""
        h = self.history
        if len(h) < 8:
            return 0.0
        mid = len(h) // 2

        def fit_speed(part):
            t = np.array([p[0] for p in part])
            t = t - t.mean()
            if np.dot(t, t) == 0.0:
                return 0.0
            return math.hypot(np.dot(t, [p[1] for p in part]) / np.dot(t, t), np.dot(t, [p[2] for p in part]) / np.dot(t, t))
        dt = 0.5 * (h[-1][0] - h[0][0])
        return (fit_speed(h[mid:]) - fit_speed(h[:mid])) / dt if dt > 0 else 0.0


def kind_of(actor):
    tid = actor.type_id
    if tid.startswith("walker."):
        return "walker"
    if tid.startswith("vehicle."):
        wheels = int(actor.attributes.get("number_of_wheels", 4))
        return "bike" if wheels == 2 else "vehicle"
    if tid == "static.prop.mesh":  # Bench2Drive's parked cars (PARKED_CAR)
        return "vehicle"
    if tid.startswith("static.prop."):
        return "object"
    return None


class Actors:
    def __init__(self, expertctl, carla, world, carla_map, hero, look_range=60.0, walker_range=40.0, keep=1.5,
                 visibility=True):
        self.ex = expertctl
        self.carla = carla
        self.world = world
        self.map = carla_map
        self.hero = hero
        self.look_range, self.walker_range, self.keep = look_range, walker_range, keep
        self.visibility = visibility
        self.tracks = {}

    # ---- detection

    def _visible(self, actor, eye):
        """Line of sight from `eye` (the lidar's position) to the box's centre or one of its upper corners: the first
        thing each ray hits must be inside the box (grown by 0.3 m)."""
        bb = actor.bounding_box
        tr = actor.get_transform()
        # a prop's mesh can stand out of its box: static.prop.trafficwarning's board faces the road 0.63 m outside it,
        # so each ray met the board just outside the box grown by 0.3 m and the sign was never seen; route 161 drove
        # into it (25 Dec)
        grow = 1.0 if kind_of(actor) == "object" else 0.3
        grown = self.carla.BoundingBox(bb.location, self.carla.Vector3D(bb.extent.x + grow, bb.extent.y + grow, bb.extent.z + 0.3))
        targets = [tr.transform(bb.location)] + [v for v in bb.get_world_vertices(tr) if v.z > tr.location.z + 0.3 * bb.extent.z][:4]
        for target in targets:
            hits = self.world.cast_ray(eye, target)
            if not hits or grown.contains(hits[0].location, tr):
                return True
        # A bike's or a pedestrian's box is low and small (CARLA's bikes: the frame, not the rider), so from 2.5 m up
        # and far back each ray meets the road just short of it: HazardAtSideLaneTwoWays 173 and 180, two bikes in the
        # lane's edge were first seen level with the car at 12-13 m/s, and hit. The rider's body too, 1.0-1.7 m up:
        # seen if the ray gets within a metre of it. And a pedestrian's head over a parked car's roof: Parking-
        # CrossingPedestrian 145, 151 and DynamicObjectCrossing 146 saw theirs first 2 m from the car's centre.
        if actor.type_id.startswith("walker.") or kind_of(actor) == "bike":
            for up in (1.0, 1.5, 1.7):
                target = self.carla.Location(tr.location.x, tr.location.y, tr.location.z + up)
                hits = self.world.cast_ray(eye, target)
                if not hits or hits[0].location.distance(target) < 1.0 or grown.contains(hits[0].location, tr):
                    return True
        return False

    def detect(self, t):
        """Update the tracks with what is visible now."""
        ego_tr = self.hero.get_transform()
        eye = self.carla.Location(ego_tr.location.x, ego_tr.location.y, ego_tr.location.z + 2.5)
        listed = self.world.get_actors()
        candidates = list(listed.filter("vehicle.*")) + list(listed.filter("walker.*")) + list(listed.filter("static.prop.*"))
        for actor in candidates:
            if actor.id == self.hero.id:
                continue
            kind = kind_of(actor)
            if kind is None:
                continue
            d = actor.get_location().distance(ego_tr.location)
            if d > (self.walker_range if kind == "walker" else self.look_range):
                continue
            if kind == "object" and max(actor.bounding_box.extent.x, actor.bounding_box.extent.y) < 0.15:
                continue  # litter, not obstacles
            # Flat things the car drives over: lower than its ground clearance, or CARLA's road debris (ControlLoss puts
            # static.prop.dirtdebris01-03 in the lane, 1.3-1.8 m across; held as blockers, route 80 waited behind the
            # first for good, 14.4 %)
            if kind == "object" and (2.0 * actor.bounding_box.extent.z < DRIVE_OVER_HEIGHT or "dirtdebris" in actor.type_id):
                continue
            if self.visibility and not self._visible(actor, eye):
                continue
            track = self.tracks.get(actor.id) or Track(actor.id, kind)
            self.tracks[actor.id] = track
            tr = actor.get_transform()
            x, y = frames.from_carla_xy(tr.location.x, tr.location.y)
            bb = actor.bounding_box
            cx, cy = frames.from_carla_xy(*_rotate(bb.location.x, bb.location.y, tr.rotation.yaw))
            track.actor = actor
            track.add(t, x + cx, y + cy, frames.from_carla_yaw(tr.rotation.yaw))
            track.length, track.width = 2.0 * bb.extent.x, 2.0 * bb.extent.y
            if actor.type_id == "static.prop.mesh":
                track.mesh_car = True
                track.length, track.width = PARKED_CAR
            elif actor.type_id in PROP_OVERHANG:  # its mesh as it stands, not its box
                track.length, track.width = track.length + 2.0 * PROP_OVERHANG[actor.type_id], track.width + 2.0 * PROP_OVERHANG[actor.type_id]
            track.emergency = kind == "vehicle" and _emergency(actor)
            track.last_seen = t
            track.actor = actor
        # tracks lapse `keep` seconds after last seen; an actor the scenario has removed is gone at once. Only the list
        # tells: to any handle but the one that destroyed it, it stays is_alive and sits at the world's origin, no error
        present = {actor.id for actor in candidates}
        for aid in [a for a, tr in self.tracks.items() if t - tr.last_seen > self.keep or a not in present]:
            del self.tracks[aid]

    def emergency_behind(self, x, y, psi, reach, half_lane):
        """The (x, y) of the nearest emergency vehicle behind the car (at x, y, heading psi, the library's frame) in its
        lane (within half_lane sideways) and within `reach`, or None."""
        best, best_d = None, reach
        c, s = math.cos(psi), math.sin(psi)
        for tr in self.tracks.values():
            # (not one standing: the police car parked with its lights on behind an accident, once gone round)
            if not tr.emergency or not tr.history or tr.speed() < EV_MOVING:
                continue
            _, tx, ty, _ = tr.history[-1]
            along, side = (tx - x) * c + (ty - y) * s, -(tx - x) * s + (ty - y) * c
            if along < -1.0 and -along < best_d and abs(side) < half_lane:
                best, best_d = (tx, ty), -along
        return best

    def emergency_ahead(self, x, y, psi):
        """Whether every emergency vehicle tracked is ahead of the car (none behind)."""
        c, s = math.cos(psi), math.sin(psi)
        return all((tr.history[-1][1] - x) * c + (tr.history[-1][2] - y) * s > 0.0
                   for tr in self.tracks.values() if tr.emergency and tr.history and tr.speed() >= EV_MOVING)

    # ---- prediction

    def _parked(self, track, t, _behind=()):
        """At rest and not waiting in traffic: hazard lights on, off the driving lanes or well off a lane's centre,
        or at rest for 4 s with nothing ahead holding it up (no vehicle within 10 m ahead in its lane that is not
        itself parked, no light). Bench2Drive route 6: three accident cars in a row 6-10 m apart, of which only the
        front one was parked; the two behind it were traffic to wait behind, for good."""
        if track.mesh_car:
            return True
        if track.kind == "bike" and track.still_since is not None:
            return self._bike_parked(track, t)
        if track.kind != "vehicle" or track.still_since is None:
            return False
        # Once parked, parked until it moves. Route 172: the background car held beyond the accident drives off as the
        # ego moves round it, and the accident cars, 10 m behind it, read as traffic held up by it: the blockers went,
        # the way round with them, and the ego stood half out in the oncoming lane.
        if track.parked_at == track.still_since:
            return True
        actor = track.actor
        lights = actor.get_light_state()
        hazard = self.carla.VehicleLightState
        if (lights & hazard.LeftBlinker) and (lights & hazard.RightBlinker):
            return True
        # (Another car's handbrake is not read: a car cannot see it. Bench2Drive's scenario cars set it, the background
        # traffic does not, and it told them apart until 27 Dec; dropped for a controller that is not Bench2Drive's.)
        loc = actor.get_location()
        wp = self.map.get_waypoint(loc, project_to_road=False, lane_type=self.carla.LaneType.Any)
        if wp is None or wp.lane_type != self.carla.LaneType.Driving:
            return True
        off_centre = wp.transform.location.distance(loc)
        if off_centre > 0.6 * wp.lane_width:
            return True
        # At rest facing against its lane: not traffic held up in it. Route 177 (26 Dec, and full26): an oncoming car
        # came round the obstacle into the car's lane and stopped nose to nose 5 m ahead, waiting for the car, which
        # followed it as a lead at rest until the watchdog. Parked, it is gone round (or passed beside) as any other.
        transform = getattr(actor, "get_transform", None)
        if (WRONG_WAY_PARKED and transform is not None and not getattr(wp, "is_junction", True) and
                t - track.still_since >= WRONG_WAY_STILL):
            turn = math.radians(transform().rotation.yaw - wp.transform.rotation.yaw)
            if math.cos(turn) < -math.cos(math.radians(WRONG_WAY_DEG)):
                return True
        # On its lane's centre line, no hazard lights: traffic held up, not parked. Bench2Drive's obstacles stand
        # 0.65-1.2 m off the centre (route_obstacles.py, vehicle_opens_door.py); the background cars it keeps beyond
        # them (LeaveSpaceInFront) stand on the centre, at rest while the ego is and moving off once it moves. Taken
        # as parked they joined the blockers, and the way round to pass them all was 30-41 m long, never clear of the
        # opposite flow (routes 38, 172, 176, 177, 178: 4.6-15 m without them). But one queued close behind a parked
        # car is held up by it for good, as the rest of a row (route 39, StaticCutIn: the car that cut in stood behind
        # a car of the static queue, both on their lane's centre; taken as traffic, the ego waited behind them for good).
        centred = off_centre < CENTRED
        if t - track.still_since < 4.0 or Actors._at_light(self, actor):
            return False
        behind_parked = False
        x0, y0, psi0 = track.history[-1][1:]
        for other in self.tracks.values():
            if other is track or other.kind not in ("vehicle", "bike"):
                continue
            dx, dy = other.history[-1][1] - x0, other.history[-1][2] - y0
            ahead = dx * math.cos(psi0) + dy * math.sin(psi0)
            side = -dx * math.sin(psi0) + dy * math.cos(psi0)
            if 0.0 < ahead < 10.0 + 0.5 * (track.length + other.length) and abs(side) < 1.5:
                if other in _behind or not self._parked(other, t, _behind + (track,)):
                    return False  # held up by one that is itself in traffic
                behind_parked = True
        return behind_parked or not centred

    def _at_light(self, actor):
        """A light showing red or amber within LIGHT_REACH ahead on its lane: what a car sees of it (CARLA's
        is_at_traffic_light, which says whether the light holds that vehicle, is not read)."""
        world = getattr(self, "world", None)
        if world is None:
            return False
        wp = self.map.get_waypoint(actor.get_location(), project_to_road=True, lane_type=self.carla.LaneType.Driving)
        if wp is None:
            return False
        green = self.carla.TrafficLightState.Green
        return any(light.get_state() != green for light in world.get_traffic_lights_from_waypoint(wp, LIGHT_REACH))

    def _bike_parked(self, track, t):
        """A bike at rest BIKE_PARKED with nothing ahead holding it up, no light: there for good, to go round.
        Route 168 (HazardAtSideLane, 25 Dec): the scenario's two bikes, followed at 2 m/s, stopped in the lane edge
        17 m from the route's end; taken as traffic, the car stood behind them until the watchdog ended it."""
        if track.parked_at == track.still_since:
            return True
        # (not one at rest since first seen: on routes 173, 179 and 180 the scenario's bikes stood 10-17 s at the
        # start, 30-60 m ahead, until it set them off)
        if not track.moved or t - track.still_since < BIKE_PARKED or Actors._at_light(self, track.actor):
            return False
        x0, y0, psi0 = track.history[-1][1:]
        for other in self.tracks.values():
            if other is track or other.kind not in ("vehicle", "bike", "walker"):
                continue
            dx, dy = other.history[-1][1] - x0, other.history[-1][2] - y0
            ahead = dx * math.cos(psi0) + dy * math.sin(psi0)
            side = -dx * math.sin(psi0) + dy * math.cos(psi0)
            if 0.0 < ahead < 10.0 + 0.5 * (track.length + other.length) and abs(side) < 1.5:
                if other.kind == "walker" or not self._parked(other, t, (track,)):
                    return False
        return True

    def _stop_ahead(self, wp):
        """How far along its lane the stop sign before the next junction is [m], or None."""
        try:
            signs = wp.get_landmarks_of_type(STOP_REACH, "206", True)
        except RuntimeError:
            return None
        return min((l.distance for l in signs), default=None)

    def _follow_lane(self, track, speed, accel, t=0.0, branch=None):
        """Centre positions along its lane at each step, at its speed (braking to rest if it is braking, or to stop at
        a stop sign ahead: STOP_*), or None if it is not going along a driving lane. At a junction, the branch nearest
        its heading."""
        carla = self.carla
        actor = track.actor
        wp = self.map.get_waypoint(actor.get_location(), project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is None:
            return None
        yaw = actor.get_transform().rotation.yaw
        if abs((wp.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0) > 35.0:
            return None
        times = np.arange(0.0, LANE_HORIZON + 1e-9, STEP)
        stop = None if wp.is_junction or t - track.stopped_at_sign < STOP_MEMORY else self._stop_ahead(wp)
        if stop is not None and (speed <= STOP_SPEED or accel < -1.0) and speed * speed <= 2.0 * STOP_DECEL * max(stop, 0.1):
            decel = speed * speed / (2.0 * max(stop, 0.1))  # to rest at the sign
            dist = np.minimum(speed * times - 0.5 * decel * times ** 2, stop) if decel > 0.0 else 0.0 * times
            dist = np.maximum.accumulate(np.maximum(dist, 0.0))
        elif accel < -1.0:  # braking: to rest
            dist = np.minimum(speed * times + 0.5 * accel * times ** 2, speed * speed / (-2.0 * accel))
        elif ACCEL_PREDICT and accel > ACCEL_MIN and speed < ACCEL_V_CAP:
            # speeding up: on to ACCEL_V_CAP at its rate (at most ACCEL_MAX). Routes 85, 86, 88 (full26): a car pulling
            # out of a side road after its stop sign, at 1-1.4 m/s and gathering speed, was taken on at that speed
            # (4 m in 3 s; it went 17) and the car turned right across it and was struck.
            a = min(accel, ACCEL_MAX)
            t_cap = (ACCEL_V_CAP - speed) / a
            dist = np.where(times < t_cap, speed * times + 0.5 * a * times ** 2,
                            speed * t_cap + 0.5 * a * t_cap ** 2 + ACCEL_V_CAP * (times - t_cap))
        else:
            dist = speed * times
        points, travelled, cur = [wp], [0.0], wp
        self._fork = None  # (branches at the first fork, the index taken, the points' index there)
        while travelled[-1] < dist[-1] + 2.0:
            nxt = cur.next(2.0)
            if not nxt:
                break
            if len(nxt) > 1 and self._fork is None and branch is not None:
                self._fork = (len(nxt), branch, len(points))
                cur = nxt[branch % len(nxt)]
            elif len(nxt) > 1:
                # a fork (into a junction): the branch whose heading BRANCH_LOOK on is nearest the car's own. 2 m in,
                # a turn's lane is still nearly straight, and on route 10 the oncoming cars, which go straight on,
                # were each predicted to turn left across the ego's nose until 10 m off (mug_r10): with a car every
                # 1.6-2.6 s no gap was ever clear
                def turn(w):
                    ahead = w.next(BRANCH_LOOK)
                    w = ahead[0] if ahead else w
                    return abs((w.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0)
                cur = min(nxt, key=turn)
                if self._fork is None:
                    self._fork = (len(nxt), nxt.index(cur), len(points))
            else:
                cur = nxt[0]
            points.append(cur)
            travelled.append(travelled[-1] + 2.0)
        if len(points) < 2:
            return None
        xs = np.array([frames.from_carla_xy(p.transform.location.x, p.transform.location.y) for p in points])
        psis = np.unwrap([frames.from_carla_yaw(p.transform.rotation.yaw) for p in points])
        tx, ty = track.history[-1][1], track.history[-1][2]
        # start from where it is, its offset from the lane centre fading over two seconds
        off = np.array([tx, ty]) - xs[0]
        fade = np.clip(1.0 - times / 2.0, 0.0, 1.0)
        x = np.interp(dist, travelled, xs[:, 0]) + fade * off[0]
        y = np.interp(dist, travelled, xs[:, 1]) + fade * off[1]
        psi = np.interp(dist, travelled, psis)
        self._points = points
        return times, x, y, psi

    def _joining(self, track, speed, accel, t, frame, ego_lanes):
        """The trajectories down the other branches at the vehicle's first fork that come out of the junction in a
        lane the ego's path takes (JOIN_BRANCHES), the one its heading picks not among them."""
        fork = self._fork
        if fork is None:
            return []
        n, taken, at = fork

        def exits_into_ego(points):
            # JOIN_PAST on from where the branch leaves the junction: at its edge the ego's lanes there read None (the
            # rows either side take in the junction's), and no branch was ever found (route 12, 26 Dec: 2 plans in 95)
            out = [p for p in points[at:] if not p.is_junction]
            if not out:
                return False
            p = out[min(len(out) - 1, JOIN_PAST)]
            cx, cy = frame.to_car(*frames.from_carla_xy(p.transform.location.x, p.transform.location.y))
            lanes = ego_lanes(float(cx), float(cy))
            return lanes is not None and lane_key(p) in lanes

        if exits_into_ego(self._points):
            return []  # the branch it is predicted down joins the ego's path already
        out = []
        for k in range(n):
            if k == taken:
                continue
            pred = self._follow_lane(track, speed, accel, t, branch=k)
            if pred is not None and exits_into_ego(self._points):
                out.append(pred)
        return out

    def _note_stop(self, track, t):
        """A car at rest: if its stop sign is just ahead, it has stopped there (STOP_DONE)."""
        wp = self.map.get_waypoint(track.actor.get_location(), project_to_road=True, lane_type=self.carla.LaneType.Driving)
        if wp is None or wp.is_junction:
            return
        stop = self._stop_ahead(wp)
        if stop is not None and stop <= STOP_DONE:
            track.stopped_at_sign = t

    def _stays_out(self, track, actor, frame, ego_lanes):
        """Whether a vehicle has no intent to use the lanes the ego is using: on a lane of its own and going along it, at
        every predicted point on a different lane from the ego's level with it, and neither reaching into one of the
        ego's lanes nor moving into one. `ego_lanes(x, y)`: Route.ego_lanes, for a car-frame point. Anything that cannot
        be told from the map (a junction, off the lanes, across them) has intent, so that it goes on being classified."""
        if track.kind != "vehicle" or actor.parked:
            return False
        driving = self.carla.LaneType.Driving
        where = track.actor.get_location()
        wp = self.map.get_waypoint(where, project_to_road=True, lane_type=driving)
        if wp is None or wp.is_junction:
            return False
        yaw = track.actor.get_transform().rotation.yaw
        off_lane = abs((wp.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0)
        if off_lane > INTENT_ALIGNED:
            return False
        for i in range(0, len(actor.t), INTENT_SAMPLES):
            mine = ego_lanes(actor.x[i], actor.y[i])
            if mine is None:
                return False
            x, y = frames.to_carla_xy(*frame.to_world(actor.x[i], actor.y[i]))
            at = self.map.get_waypoint(self.carla.Location(x, y, where.z), project_to_road=True, lane_type=driving)
            if at is None or at.is_junction or lane_key(at) in mine:
                return False
        mine = ego_lanes(actor.x[0], actor.y[0])
        lane_yaw = frames.from_carla_yaw(wp.transform.rotation.yaw)
        left = (-math.sin(lane_yaw), math.cos(lane_yaw))
        lx, ly = frames.from_carla_xy(wp.transform.location.x, wp.transform.location.y)
        offset = (track.history[-1][1] - lx) * left[0] + (track.history[-1][2] - ly) * left[1]
        vx, vy = track.velocity()
        drift = vx * left[0] + vy * left[1]
        half = 0.5 * wp.lane_width
        for side, beside in ((1.0, wp.get_left_lane()), (-1.0, wp.get_right_lane())):
            if beside is None or lane_key(beside) not in mine:
                continue
            reach = side * offset + 0.5 * track.width - half  # how far over that edge
            if reach > INTENT_REACH or (side * drift > INTENT_DRIFT and reach + side * drift * INTENT_AHEAD > 0.0):
                return False
        return True

    def scene_actors(self, t, frame, ego_lanes=None, join_lanes=None):
        """expertctl.Actor for every track, with its predicted trajectory, in the car's frame (`frame`: the car's
        true pose, as a detector on the car reports what it sees relative to the car). The tracks themselves are kept
        in the world, where they stand still when the car moves. With `ego_lanes` (Route.ego_lanes for this plan's
        path, for a car-frame point), each actor's `stays_out` is worked out."""
        ex = self.ex
        kinds = {"vehicle": ex.Actor.Kind.vehicle, "bike": ex.Actor.Kind.bike, "walker": ex.Actor.Kind.walker,
                 "object": ex.Actor.Kind.object}
        out = []
        gone = []
        for track in list(self.tracks.values()):
            _, x0, y0, psi0 = track.history[-1]
            vx, vy = track.velocity()
            speed = math.hypot(vx, vy)
            a = ex.Actor()
            a.id = track.id
            a.kind = kinds[track.kind]
            a.length, a.width = max(track.length, 0.5), max(track.width, 0.5)
            try:  # both read the actor (its lights, its lane): one the scenario has just removed answers nothing
                a.parked = self._parked(track, t)
                if a.parked:
                    track.parked_at = track.still_since
                predicted = None
                joining = []
                if track.kind == "vehicle" and speed >= 0.5:
                    predicted = self._follow_lane(track, speed, track.accel(), t)
                    if JOIN_BRANCHES and predicted is not None and join_lanes is not None and not track.emergency:
                        fork, points = self._fork, self._points
                        joining = self._joining(track, speed, track.accel(), t, frame, join_lanes)
                        self._fork, self._points = fork, points
                elif track.kind == "vehicle" and speed < 0.3 and not a.parked:
                    self._note_stop(track, t)
            except RuntimeError:
                gone.append(track.id)
                continue
            rate = track.yaw_rate() if track.kind in ("vehicle", "bike") and speed >= 1.0 else 0.0
            if abs(rate) >= YAW_RATE_MIN:
                turned = psi0 + rate * TURN_TAU * (1.0 - math.exp(-TURN_CHECK / TURN_TAU))
                lane_psi = None if predicted is None else float(np.interp(TURN_CHECK, predicted[0], np.unwrap(predicted[3])))
                if lane_psi is None or abs((lane_psi - turned + math.pi) % (2.0 * math.pi) - math.pi) > TURN_OFF:
                    predicted = _on_turn(x0, y0, psi0, speed, rate)
            if predicted is None:  # constant velocity (at rest for a parked car or an object)
                times = np.arange(0.0, HORIZON + 1e-9, STEP)
                moving = track.kind != "object" and not a.parked and speed >= 0.2
                psi = math.atan2(vy, vx) if moving and track.kind == "walker" else psi0
                predicted = (times, x0 + (vx * times if moving else 0.0 * times), y0 + (vy * times if moving else 0.0 * times),
                             np.full_like(times, psi))
            times, x, y, psi = predicted
            cx, cy = frame.to_car(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
            a.t, a.x, a.y, a.psi = [list(map(float, v)) for v in (times, cx, cy, np.asarray(psi) - frame.psi)]
            if ego_lanes is not None:
                try:
                    a.stays_out = self._stays_out(track, a, frame, ego_lanes)
                except RuntimeError:
                    gone.append(track.id)
                    continue
            # at rest WAIT_STILL level with or behind the car, within WAIT_REACH of it: waiting on it (route 34, 25 Dec:
            # a car of the left lane's flow stopped 2.6 m beside the car, half out round a parked car; its reach grown
            # over the horizon took in the car's way on, and the two stood for good)
            if (track.kind == "vehicle" and not a.parked and speed < 0.3 and track.still_since is not None
                    and t - track.still_since >= WAIT_STILL and float(cx[0]) < WAIT_AHEAD and abs(float(cy[0])) < WAIT_REACH):
                a.waiting = True
            if hasattr(a, "emergency"):  # (a build from before the field)
                a.emergency = bool(track.emergency)
            out.append(a)
            for times_j, x_j, y_j, psi_j in joining:  # the same car, down a branch into the ego's lanes
                g = ex.Actor()
                g.id, g.kind, g.length, g.width = -track.id, a.kind, a.length, a.width
                cxj, cyj = frame.to_car(np.asarray(x_j, dtype=float), np.asarray(y_j, dtype=float))
                g.t, g.x, g.y, g.psi = [list(map(float, v)) for v in (times_j, cxj, cyj, np.asarray(psi_j) - frame.psi)]
                out.append(g)
                break  # one is enough: the nearest branch into the ego's lanes
        for aid in gone:
            del self.tracks[aid]
        return out


def _on_turn(x0, y0, psi0, speed, rate):
    """Its yaw rate fading over TURN_TAU, at its speed, for HORIZON (YAW_RATE_MIN)."""
    times = np.arange(0.0, HORIZON + 1e-9, STEP)
    psi = psi0 + rate * TURN_TAU * (1.0 - np.exp(-times / TURN_TAU))
    x, y = [x0], [y0]
    for k in range(1, len(times)):
        mid = 0.5 * (psi[k] + psi[k - 1])
        x.append(x[-1] + speed * STEP * math.cos(mid))
        y.append(y[-1] + speed * STEP * math.sin(mid))
    return times, np.array(x), np.array(y), psi


def _emergency(actor):
    """An emergency vehicle: CARLA's special_type says so, or its blueprint is a fire truck, ambulance or police car.
    Bench2Drive's OppositeVehicleTakingPriority sends one (special_type "emergency" asked for at spawn) across the
    junction at 16.7 m/s, and neither its special_type nor its siren lights read so from the actor (routes 14, 16, 47,
    87, 29 Nov: gone in ahead of it and struck). A parked one (the police car behind an accident) is not yielded to
    (EV_MOVING)."""
    # by its kind only, as a camera sees it (CARLA's special_type attribute is not read: a car cannot see it)
    return any(k in actor.type_id for k in EMERGENCY_TYPES)


def _rotate(x, y, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y
