"""SimLingo driving through the urban NMPC, as a leaderboard agent: SimLingo's predicted path is the route the NMPC
plans along and its speed waypoints the speed asked for, in place of its PID (LingoAgent.control_pid). The world
model (middle_layer/perception/sensors) adds, as constraints, what the car must keep clear of and the rules it must keep: the
visible actors, the lanes, the lights and signs.

    scripts/run_bench2drive.sh --agent simlingo_nmpc --routes 0-9 [--no-cot] [--fast]

Everything the NMPC sees is in the car's own frame, as SimLingo predicts in it: the car at the origin, its path,
and the world model's actors, lanes and stops as a sensor on the car would report them. The car's state is what it
measures: the speedometer, the IMU's forward acceleration, the steering it commanded. Between plans the last plan
is carried into the new frame by odometry (speed and compass). No global position is used for driving; the world
model reads its ground truth through the car's true pose, as the stand-in for perception it is.

Each tick (20 Hz) SimLingo's bookkeeping runs (GNSS, its filter, its route planner: LingoAgent.tick without the
camera). SimLingo's model runs in its own process on its own CPUs (expert/simlingo_worker.py, expert/cpus.py): every
SIMLINGO_EVERY ticks (1 Hz) that tick's camera is sent to it, and its prediction is taken SIMLINGO_LATENCY ticks
later, as a car would get it, so the simulation goes on while it thinks; in between, the last prediction is held,
its path carried into the car's frame now by odometry and its speeds taken from the prediction's age on. Every
PLAN_EVERY ticks a new path, the scene and a planner step (nmpc/), the step solved on the NMPC's own CPUs and
its plan taken NMPC_LATENCY ticks later. SimLingo's path is planned along only while it is a manoeuvre, a lane change
or a turn (it leaves the lane the car is in: expertctl.PathIntent); otherwise the NMPC keeps to the lane's centre, and
SimLingo's speeds count only when they ask to stop. A plan that fails to solve is never driven (expert/plan_hold.py). Then the plan sampled a little ahead (by the actuation's lags) for the
acceleration and road-wheel angle, and those as throttle, brake and steer (expert/mkz_actuation.py). Both latencies
are counted in ticks, not wall-clock time, so a run does not depend on how fast the machine is: if a result is not
ready when due, the tick waits for it. SimLingo's restart creep (forced throttle after a long stop) is off: the NMPC
decides when to move. With SAVE_PATH set (run_bench2drive.sh sets it), each route's ticks are logged to
<SAVE_PATH>/<route>/nmpc.jsonl. With NMPC_LIVE_PORT set (run_bench2drive.sh --live), each plan is also shown live in
a browser (expert/live_view.py).
"""
import concurrent.futures
import contextlib
import json
import math
import os
import socket
import subprocess
import sys
from multiprocessing.connection import Connection

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [p for p in (os.path.join(REPO, "build", "python"), REPO) if p not in sys.path]

import carla  # noqa: E402
import hydra  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import agent_simlingo  # noqa: E402  (SimLingo's team_code, on PYTHONPATH)
from agent_simlingo import LingoAgent  # noqa: E402
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider  # noqa: E402

import expertctl  # noqa: E402
from expert import cpus, frames, live_view, simlingo_ref, timing  # noqa: E402
from expert.mkz_actuation import MKZActuation, rate_limited  # noqa: E402
from expert.plan_hold import PlanHold  # noqa: E402
from middle_layer.perception.sensors.actors import Actors  # noqa: E402
from middle_layer.perception.sensors.map import Route  # noqa: E402
from middle_layer.perception.sensors.sight import Sight  # noqa: E402

DT = 0.05  # [s] a tick
PLAN_EVERY = 4  # ticks between plans (5 Hz)
NMPC_LATENCY = 1  # ticks from a plan's scene to its use: the NMPC has 50 ms, as it would in a car
SIMLINGO_EVERY = 10  # ticks between SimLingo's predictions (2 Hz)
REVERSE_SPEED = 1.5  # [m/s] backing up to see past a blocker
REVERSE_THROTTLE = 0.4
# Launching from rest as PDM-Lite does (route 10: throttle 1.0 off the brake, 0.05 to 5.0 m/s in 0.95 s): full
# throttle once a plan from (near) rest gains LAUNCH_GAIN in 1 s, until the plan 0.5 s on is within LAUNCH_END of the
# speed. The plan's jerk limit ramped each start from the measured acceleration (0.8-0.95 then 0.7 throttle, 0.15 s
# slower to 5 m/s), where crossing.cpp judges gaps on a full-throttle launch.
LAUNCH_FROM, LAUNCH_GAIN, LAUNCH_END = 0.5, 2.0, 1.0  # [m/s]
LIGHT_NEAR = 8.0  # [m] a red or amber light's line this near the car (from its centre of mass): at rest there the wheels stay
# The speed limit as PDM-Lite reads it: its table of the map's limits (SimLingo's team_code/speed_limits/<map>_speed_
# limits.npy: CARLA x, y, z and km/h), the nearest point within SPEED_TABLE_NEAR. CARLA's get_speed_limit (the last
# sign passed) said 30 km/h through route 10's junction where the table says 50, and the left turn across the stream
# was held to 8.33 m/s where PDM-Lite takes it at 10 (0.72 of 50 km/h); the car crossed ahead of was on it 3.15 s
# after the start (routelane_r10).
SPEED_TABLE_NEAR = 10.0  # [m]
# The speed asked for at most: CARLA's sign limit, or PDM-Lite's target where that is higher (PDM_TARGET_RATIO of its
# table's limit: its ratio_target_speed_limit). The table's 50 km/h in full, where CARLA's sign says 30, sent route 4's
# overtake past the works at up to 70 km/h, its check on the oncoming lane reaching that much further, and the car
# called it off half out and stopped beside the works (reg4_r4).
PDM_TARGET_RATIO = 0.72
SPEED_TABLE = False  # PDM-Lite's speed table (off 27 Dec: the posted limit only)
LOOK_RANGE = 150.0  # [m] the world model reports vehicles this far off (and in line of sight)
# An emergency vehicle behind in the car's lane within EV_REACH: the car moves to the next lane and keeps to it until
# the vehicle is ahead (YieldToEmergencyVehicle: it follows the car in its lane at the car's speed plus 25 km/h and the
# car fails unless it is ahead by the end; PDM-Lite moves over once it is within reach, autopilot.py)
EV_REACH = 60.0  # [m]
EV_AHEAD = (-2.0, 45.0)  # [m] an emergency vehicle this far ahead (and no further to either side) is approached slowly
EV_CAUTION = 4.0  # [m/s] at most
# SimLingo asking to stop well back from a stopped car in the lane, with no stop line, light or pedestrian before it:
# the car closes up to its usual place behind it (the planner's stay_behind / lead) rather than standing CLOSE_GAP or
# more back. BlockedIntersection removes its blocker only once the car is within 13 m of it (centre to centre); route 21
# stood 21 m off for good, SimLingo asking to stop, while PDM-Lite follows the car up to it and goes on.
CLOSE_GAP = 6.0  # [m] the car's front to the stopped car's rear, beyond which it closes up
CLOSE_RANGE = 30.0  # [m] a stopped car further off than this is not closed up on
# The lane the route goes on in is clear to go over into when no vehicle in it is nearer than this, centre to centre:
# behind, ROUTE_GAP_BEHIND plus a second of its speed and ROUTE_CLOSING seconds of what it gains on the car; ahead,
# ROUTE_GAP_AHEAD plus ROUTE_CLOSING seconds of what the car gains on it. A car coming up fast is given room (routes 117
# and 67: over with a car coming up 8 m behind, struck); slow traffic leaves gaps of a few lengths (routes 94, 128, 129:
# a queue in the exit lane, clear of nothing within 35 m behind, the car never went over and left the route).
ROUTE_GAP_BEHIND, ROUTE_GAP_AHEAD, ROUTE_CLOSING = 8.0, 7.0, 2.0  # [m], [m], [s]
# and the follower's headway: 0.5 s (25 Dec; was 1 s): Bench2Drive's flows the route goes over into leave 15-42 m (routes 94, 95),
# 20-40 m (140) between cars, and at 1 s the change never fitted: the car kept its lane past the exit (route_dev)
ROUTE_HEADWAY = 0.5  # [s]
ROUTE_BLOCKED_AHEAD = 40.0  # [m] a thing standing in the lane the route goes on in, this near ahead: not over into it
# Not clear, with a vehicle in it beside or ahead of the car: the car falls back behind it, held this much under its
# speed, to go over behind it (as PDM-Lite does); none beside or ahead, only ones coming up, it keeps on.
ROUTE_FALL_BACK = 2.0  # [m/s]
ROUTE_FALL_BACK_MIN = 3.0  # [m/s] and not below this
JOIN_OFF = 2.5  # [m] a branch's end this near the path is in the ego's way (route 11, 26 Dec: one 18 m to its side was taken in)
UNCAUSED_REST_STILL = True  # a vehicle at rest counts as a still thing for an uncaused stop (route 47)
FALL_BACK_FORK = 80.0  # [m] the fall-back is kept through a merge only with a junction this near ahead
JUNCTION_MU = 1.8  # friction coefficient in junctions (the core's junction_mu; 1.4 tried 25 Dec: turns struck, routes 99 104 106 108 11 201)
# (on again, 25 Dec, with FORK_WAIT: off, the dev5 sweep lost 94 and 95, "deviated from the route", both won with it)
FORK_STOP_ON = False  # on with FORK_WAIT tried 25 Dec (dev7): 129 struck, 131 off route, exits still missed
FORK_WAIT = 10.0  # [s] at rest at the fork stop this long, no gap come: it is let go (route 131, 25 Dec: held 30 s for good)
FORK_STOP = 6.0  # [m] short of the junction where the route's lane and the car's part, waiting to go over (_path)
FORK_HOLD = 1.5  # [m] the fork stop still held with the front this far past it
CHANGE_REACH = (15.0, 3.0)  # [m], [s]: going over into the route's lane, the car's own lane is kept in the band this far ahead
# A car close behind in the car's lane, as fast as the car or faster (just gone in ahead of it, into a stream): SimLingo's
# slowing is not followed while nothing is ahead (the planner still keeps to leads, lights and signs). Route 209
# (30 Nov): in ahead of a car of the stream at 9.5 m/s, then SimLingo's speeds took it down to 6.9 m/s and the car
# behind ran into it.
PRESSED_GAP = (4.0, 1.2)  # [m], [s]: the car behind's front within this (plus this many seconds of its speed) of the rear
STOP_UNCAUSED_GAP = 1.0  # [s] SimLingo's stop gone this long: the wait for STOP_UNCAUSED starts again
STOP_UNCAUSED = 6.0  # [s] SimLingo stopped with nothing ahead this long: its stop is dropped
UNCAUSED_RANGE = 30.0  # [m] how far ahead along the path there must be nothing for that
UNCAUSED_V = 4.0  # [m/s] the most it then goes while SimLingo still asks to stop
UNCAUSED_STILL_REACH = 1.3  # [m] half the car and 0.4 m: a thing at rest further off the path is beside it, not in its way
HALF_LENGTH = 2.45  # [m] the MKZ's front from its origin
EV_SAME_LANE = 2.0  # [m] sideways, the vehicle is in the car's lane
SIMLINGO_LATENCY = 6  # ticks from SimLingo's camera frame to its prediction's use: on its own core of an L4
                      # machine it takes 290 ms (60 preprocessing, 230 the model), so 300 ms would hold in real time
METRIC_EVERY = 200  # ticks between writes of SimLingo's metric_info.json (and at the end)
COM_AHEAD = 0.30  # the MKZ's centre of mass ahead of its origin [m] (docs/vehicle_parameters.md)
WORKER_START_TIMEOUT = 600.0  # [s] for the worker to load SimLingo's model


def get_entry_point():
    return "SimLingoNMPCAgent"



def _speed_limit_table(map_name):
    """(KD-tree of the points, their limits [km/h]) from PDM-Lite's table for the map, or None where there is none."""
    path = os.path.join(os.path.dirname(os.path.abspath(agent_simlingo.__file__)), "speed_limits",
                        f"{map_name}_speed_limits.npy")
    if not os.path.exists(path):
        print(f"no speed limit table {path}: CARLA's limits", flush=True)
        return None
    from scipy.spatial import cKDTree
    data = np.load(path, allow_pickle=True).item()
    return cKDTree(np.asarray(data["locations"], dtype=float)), np.asarray(data["speed_limits"], dtype=float)

class _NoModel:
    """Stands in for SimLingo's model in this process, where LingoAgent.setup would load it (it runs in the worker):
    every attribute and every call is itself."""

    def __getattr__(self, name):
        return self

    def __call__(self, *args, **kwargs):
        return self


@contextlib.contextmanager
def _without_model():
    instantiate, load = hydra.utils.instantiate, torch.load
    hydra.utils.instantiate, torch.load = _NoModel(), (lambda *a, **k: {})
    try:
        yield
    finally:
        hydra.utils.instantiate, torch.load = instantiate, load


class _Worker:
    """SimLingo's model in its own process (expert/simlingo_worker.py): one request at a time."""

    def __init__(self, setup_args):
        mine, theirs = socket.socketpair()
        env = dict(os.environ, SIMLINGO_WORKER_FD=str(theirs.fileno()))
        self.proc = subprocess.Popen([sys.executable, "-u", os.path.join(REPO, "expert", "simlingo_worker.py")],
                                     env=env, pass_fds=(theirs.fileno(),))
        theirs.close()
        self.conn = Connection(mine.detach())
        self.conn.send(setup_args)
        if self.recv(WORKER_START_TIMEOUT) != "ready":
            raise RuntimeError("SimLingo's worker did not start")

    def send(self, request):
        self.conn.send(request)

    def recv(self, timeout=None):
        waited = 0.0
        while not self.conn.poll(1.0):
            waited += 1.0
            if self.proc.poll() is not None:
                raise RuntimeError(f"SimLingo's worker exited ({self.proc.returncode})")
            if timeout is not None and waited >= timeout:
                raise RuntimeError(f"SimLingo's worker did not answer in {timeout:g} s")
        try:
            return self.conn.recv()
        except (EOFError, OSError) as e:
            raise RuntimeError(f"SimLingo's worker exited (see its traceback above): {e!r}") from None

    def close(self):
        try:
            self.conn.send(None)
            self.proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            self.proc.kill()
        self.conn.close()


def _problem_record(t, pr, path, decision):
    """The chosen candidate's problem as the NMPC got it, with its path and plan: enough to solve it again offline
    (scripts/replay_problem.py), to see which row holds a plan (route 8's merges crawl where the drive they were judged
    on goes; todo 0T0 a2). Not rounded: a replay should match."""
    f = lambda xs: [float(v) for v in xs]
    return {"t": t, "label": decision.label,
            "path": [[float(q.x), float(q.y)] for q in path.piece_poses] + [[float(q.x), float(q.y)] for q in [path.pose(path.length)]],
            "ego": [pr.ego.x, pr.ego.y, pr.ego.psi, pr.ego.v, pr.ego.a, pr.ego.delta],
            "corridor": [f(pr.corridor.s), f(pr.corridor.lo), f(pr.corridor.hi), f(pr.corridor.ref)],
            "v_max": pr.v_max, "v_ref_t": f(pr.v_ref_t), "v_ref": f(pr.v_ref),
            "movers": [[f(m.t), f(m.s), f(m.e_y), m.radius, m.growth, m.margin] for m in pr.movers],
            "leads": [[f(l.t), f(l.s_rear)] for l in pr.leads],
            "gates": [[g.s, g.t_from, g.t_to, g.before, g.route_end, g.taper] for g in pr.gates],
            "chasers": [[f(c.t), f(c.s_front), c.t_from] for c in pr.chasers],
            "a_lat_ref": pr.a_lat_ref, "follow_gap": pr.follow_gap, "follow_time_gap": pr.follow_time_gap,
            "a_max": pr.a_max, "w_accel": pr.w_accel, "w_lat": pr.w_lat, "pt": pr.t,
            "plan": {"times": f(decision.plan.times), "x": decision.plan.x.tolist(), "success": bool(decision.plan.success)}}


def _merge_id(label):
    """The stream car a merge candidate goes in ahead of ("merge:<id>"), or None."""
    try:
        return int(label.split(":")[1])
    except (IndexError, ValueError):
        return None


def _scene_record(t, sc, path):
    """The scene a plan was made from, with its path: enough to run the planner on it again offline
    (scripts/replay_scene.py), with other options."""
    f = lambda xs: [float(v) for v in xs]
    return {"t": t,
            "path": [[float(q.x), float(q.y)] for q in path.piece_poses] + [[float(q.x), float(q.y)] for q in [path.pose(path.length)]],
            "ego": [sc.ego.x, sc.ego.y, sc.ego.psi, sc.ego.v, sc.ego.a, sc.ego.delta], "st": sc.t, "v_max": sc.v_max,
            "v_traffic": sc.v_traffic,
            "v_ref_t": f(sc.v_ref_t), "v_ref": f(sc.v_ref), "line_s": f(sc.line_s), "line_e": f(sc.line_e),
            "lanes": [[l.s_from, l.s_to, l.lo, l.hi, l.left_width, l.left_oncoming, l.left_allowed, l.road_lo, l.road_hi,
                       l.right_width, l.right_oncoming, l.right_allowed, l.way_lo, l.way_hi, l.junction] for l in sc.lanes],
            "actors": [[a.id, str(a.kind).split(".")[-1], a.length, a.width, a.parked, a.stays_out, f(a.t), f(a.x), f(a.y),
                        f(a.psi), bool(getattr(a, "emergency", False))] for a in sc.actors],
            "stops": [[st.id, str(st.kind).split(".")[-1], st.s] + ([st.at] if math.isfinite(st.at) else []) for st in sc.stops],
            "sight": [sc.sight_left, sc.sight_right], "asks_change": sc.asks_change}


def _line_unusable(route):
    """SimLingo's line (car frame, x ahead) goes nowhere: back on itself, or round more than sideways ahead (route 94:
    its points ran backwards; route 128: 8 m to the side within 5 m ahead)."""
    pts = [(float(x), float(y)) for x, y in route]
    if len(pts) < 2:
        return True
    if any(b[0] < a[0] - 0.5 for a, b in zip(pts, pts[1:])):
        return True
    ahead = [p for p in pts if p[0] > 0.0]
    return not ahead or abs(ahead[-1][1]) > ahead[-1][0]


class _Job:
    """A planner step being solved on the NMPC's thread, with the scene it was made from (for the log)."""

    def __init__(self, future, tick, t, scene, path, s_now, s_simlingo, frame, route, intent):
        self.future, self.tick, self.t = future, tick, t
        self.scene, self.path, self.s_now, self.s_simlingo = scene, path, s_now, s_simlingo
        self.frame, self.route = frame, route  # the car's true pose then; SimLingo's path carried to it (y right)
        self.intent = intent  # for the log: [a manoeuvre, SimLingo's offset from the lane (+ left), it asks to stop]


class SimLingoNMPCAgent(LingoAgent):
    def setup(self, path_to_conf_file, route_index=None):
        assert agent_simlingo.USE_UKF, "the bookkeeping here follows LingoAgent.tick with its filter on"
        with _without_model():
            super().setup(path_to_conf_file, route_index)
        self.config.stuck_threshold = float("inf")  # no forced creep past the NMPC
        self.started = False
        self.log_file = None
        self.live = None
        self.held = None  # SimLingo's last prediction: speed waypoints, route, words
        self.reversing = False  # backing up as the planner asked (Decision.reverse), in place of its plan
        self.speed_signed = 0.0
        self.held_step = 0  # the tick of its camera frame
        self.held_odometry = None  # the car's motion since then
        self.request = None  # (tick, odometry since then) of the prediction being made
        self.worker = _Worker((path_to_conf_file, route_index))
        self.nmpc_thread = concurrent.futures.ThreadPoolExecutor(1, initializer=cpus.pin, initargs=("nmpc",))

    @timing.timed("agent.run_step")
    def run_step(self, input_data, timestamp, sensors=None):
        """LingoAgent.run_step with SimLingo's model in its worker and the NMPC in place of its PID."""
        self.step += 1
        if not self.initialized:
            self._init()
            self.control = carla.VehicleControl(steer=0.0, throttle=0.0, brake=1.0)
            with timing.stage("run_step.measure"):
                self._measure(input_data)
            return self.control
        with timing.stage("run_step.measure"):
            speed, measured = self._measure(input_data)
            compass = float(input_data["imu"][1][-1])
            for odometry in (self.held_odometry, self.request and self.request[1]):
                if odometry is not None:
                    odometry.update(self._travel_speed(speed), compass, DT)
        self._simlingo(input_data, speed, measured, compass)
        steer, throttle, brake = self.control_pid(input_data["imu"][1], speed, timestamp)
        control = carla.VehicleControl(steer=float(steer), throttle=float(throttle), brake=float(brake),
                                       reverse=bool(self.reversing))
        # CARLA will not let the car drive in the initial frames; braking keeps SimLingo's filter right
        self.control = carla.VehicleControl(0.0, 0.0, 1.0) if self.step < self.config.inital_frames_delay else control
        with timing.stage("run_step.metric"):
            self.metric_info[self.step] = self.get_metric_info()
            if self.step % METRIC_EVERY == 0:
                self._write_metric_info()
        return self.control

    def _measure(self, input_data):
        """SimLingo's bookkeeping for this tick, as LingoAgent.tick does it (GNSS, its filter, its route planner, the
        commands), without the camera and the prompt: the speed, and what the worker needs to build the model's input
        as LingoAgent.tick would (the bookkeeping's results and its state before them)."""
        state = {"commands": list(self.commands), "last_command": self.last_command,
                 "last_command_tmp": self.last_command_tmp, "target_point_prev": self.target_point_prev}
        gps_pos = self._route_planner.convert_gps_to_carla(input_data["gps"][1])
        compass = agent_simlingo.t_u.preprocess_compass(input_data["imu"][1][-1])
        speed = input_data["speed"][1]["speed"]
        z = np.array([gps_pos[0], gps_pos[1], agent_simlingo.t_u.normalize_angle(compass), speed])
        if not self.filter_initialized:
            self.ukf.x = z
            self.filter_initialized = True
        try:
            self.ukf.predict(steer=self.control.steer, throttle=self.control.throttle, brake=self.control.brake)
            self.ukf.update(z)
        except np.linalg.LinAlgError:
            # Its covariance no longer positive definite (route 170, half its runs: "1-th leading minor ... not
            # positive definite" in the sigma points, the agent crashed and the route ended there): started again
            # from this measurement, as at the first tick (agent_simlingo.py sets P so).
            self.ukf.x = z
            self.ukf.P = np.diag([0.5, 0.5, 0.000001, 0.000001])
        filtered = np.array(self.ukf.x)
        self.state_log.append(filtered)
        route = list(self._route_planner.run_step(np.append(filtered[0:2], gps_pos[2])))
        target_point, far_command = route[1] if len(route) > 1 else route[0]
        if self.last_command_tmp != far_command:
            self.last_command = self.last_command_tmp
        self.last_command_tmp = far_command
        if (target_point != self.target_point_prev).all():
            self.target_point_prev = target_point
            self.commands.append(far_command.value)
        self.speed_signed = float(speed)  # negative backing up
        return max(float(speed), 0.0), dict(state, gps_pos=gps_pos, filtered=filtered, route=route)

    def _simlingo(self, input_data, speed, measured, compass):
        """Send this tick's camera to SimLingo's worker every SIMLINGO_EVERY ticks; take its prediction SIMLINGO_LATENCY
        ticks after (at once for the first, when there is nothing to hold)."""
        if self.request is None and (self.held is None or self.step - self.held_step >= SIMLINGO_EVERY):
            with timing.stage("run_step.simlingo_send"):
                frame = input_data["imu"][0]
                self.worker.send(dict(measured, input_data={
                    "rgb_0": input_data["rgb_0"], "imu": input_data["imu"], "speed": input_data["speed"],
                    "gps": (frame, None)}))
                odometry = simlingo_ref.Odometry()
                odometry.heading = compass  # the car's frame now
                self.request = (self.step, odometry)
            timing.flag("simlingo_sent", True)
        if self.request is not None and (self.held is None or self.step - self.request[0] >= SIMLINGO_LATENCY):
            with timing.stage("run_step.simlingo_wait"):
                reply = self.worker.recv()
            self.held = (reply["speed_wps"], reply["route"], reply["language"])
            self.held_step, self.held_odometry = self.request
            self.request = None
            timing.flag("simlingo_received", True)
            timing.flag("simlingo.preprocess_ms", round(reply["preprocess_ms"], 2))
            timing.flag("simlingo.model_ms", round(reply["model_ms"], 2))

    def _start(self):
        world = CarlaDataProvider.get_world()
        self.hero = CarlaDataProvider.get_hero_actor()  # for the world model only: where its stand-in sensors are
        carla_map = world.get_map()
        end = self._global_plan_world_coord[-1][0].location
        route_xy = [frames.from_carla_xy(tr.location.x, tr.location.y) for tr, _ in self._global_plan_world_coord]
        self.route = Route(expertctl, carla, world, carla_map, frames.from_carla_xy(end.x, end.y), route_xy)
        # vehicles reported to LOOK_RANGE: an overtake at 50 km/h needs 100-140 m of oncoming lane seen clear
        self.actors = Actors(expertctl, carla, world, carla_map, self.hero, look_range=LOOK_RANGE)
        self.yielding = False  # moving over for an emergency vehicle (EV_REACH)
        self.route_change = 0  # the side the route goes on in, when not the car's lane (_path)
        self.route_fall_back = None  # the speed to fall back at to go over into it behind a car (_lane_taken)
        self.uncaused_since = None  # since when SimLingo has stopped the car for nothing it can see
        self.uncaused = False  # its stop dropped (STOP_UNCAUSED), until it asks to go again
        self.sight = Sight(carla, world, carla_map, self.hero)
        self.speed_limits = _speed_limit_table(carla_map.name.split("/")[-1])
        self.params = expertctl.VehicleParams.from_file(os.path.join(REPO, "config", "vehicles", "mkz2020.json"))
        self.body = expertctl.Body(length=4.89, width=1.84 + 0.2, cg_to_center=0.31)  # mirrors on the width
        self.nmpc_options = expertctl.UrbanOptions()
        self.nmpc_options.a_min = -4.6  # the braking limit
        # the friction in junctions, plans and judging alike: 1.4 (25 Dec), not the core's 1.8; at 1.8 the turns were
        # taken fast enough to cut in on the cars waiting beside them (routes 10, 13, 88 struck them, pass at 1.4; at
        # 1.0 the left turns across a stream stood, routes 45, 104, 214). NMPC_JUNCTION_MU: for trials.
        self.nmpc_options.junction_mu = float(os.environ.get("NMPC_JUNCTION_MU") or JUNCTION_MU)
        # 2 s ahead in 25 steps: 20 of 50 ms over the first second (a tick each), 5 of 200 ms over the second
        self.nmpc_options.horizon, self.nmpc_options.fine = 2.0, 1.0
        self.nmpc_options.h_fine, self.nmpc_options.h = 0.05, 0.2
        self.nmpc_options.jit = True
        self.nmpc_options.cache_dir = os.path.join(REPO, "build", "urban_cache")
        os.makedirs(self.nmpc_options.cache_dir, exist_ok=True)
        self.planner = None  # made with the first path
        self.actuation = MKZActuation(os.path.join(REPO, "config", "vehicles", "mkz2020_actuation.json"), dt=DT)
        self.odometry = simlingo_ref.Odometry()
        self.ticks = 0
        self.plan = self.decision = self.job = None
        self.hold = PlanHold()
        self.t_plan = 0.0
        self.steer = self.a_filtered = self.delta_command = 0.0
        self.launching = False
        self.at_light = False  # a red or amber light just ahead, at the last plan (LIGHT_NEAR)
        self.logged_step = None  # the last prediction written to the log
        self.intent = expertctl.PathIntent()
        save = os.environ.get("SAVE_PATH")
        if save:
            route = os.path.basename(os.environ.get("ROUTES", "route")).replace(".xml", "")
            os.makedirs(os.path.join(save, route), exist_ok=True)
            self.log_file = open(os.path.join(save, route, "nmpc.jsonl"), "w")
            # the chosen candidate's whole problem each plan, to solve again offline (scripts/replay_problem.py)
            self.problem_file = open(os.path.join(save, route, "problems.jsonl"), "w")
            # and the scene it was made from, to run the planner again offline (scripts/replay_scene.py)
            self.scene_file = open(os.path.join(save, route, "scenes.jsonl"), "w")
        port = os.environ.get("NMPC_LIVE_PORT")
        if port:
            try:
                self.live = live_view.LiveView(int(port))
                print(f"NMPC live view: http://localhost:{port} (from another machine: ssh -L {port}:localhost:{port})",
                      flush=True)
            except OSError as e:
                print(f"NMPC live view not started: {e}", flush=True)
        self.started = True

    def _speed_limit(self):
        """The limit where the car is [km/h]: PDM-Lite's table for the map (_speed_limit_table) at the nearest point
        within SPEED_TABLE_NEAR, else CARLA's (the last sign the car passed)."""
        if self.speed_limits is not None:
            tree, limits = self.speed_limits
            loc = self.hero.get_location()
            d, i = tree.query((loc.x, loc.y, loc.z))
            if d < SPEED_TABLE_NEAR:
                return float(limits[i])
        return self.hero.get_speed_limit()

    def _path(self, route, frame, ego):
        """The path for this plan and where SimLingo's part of it ends: the lane the car is in, unless SimLingo's path
        leaves it. `route`: SimLingo's path in the car's frame now (y right)."""
        self.on_turn = False
        # yielding to an emergency vehicle: begun when one is behind in the car's lane, over once none is behind
        avoid = None
        if self.yielding and self.actors.emergency_ahead(frame.x, frame.y, frame.psi):
            self.yielding = False
        if not self.yielding and self.actors.emergency_behind(frame.x, frame.y, frame.psi, EV_REACH, EV_SAME_LANE):
            self.yielding = True
        if self.yielding:  # where it is now, in any lane (the car's path leaves its lane only while it is in the car's)
            avoid = self.actors.emergency_behind(frame.x, frame.y, frame.psi, LOOK_RANGE, math.inf)
        lane = self.route.lane_path(frame, avoid=avoid)
        # the route goes on in the lane beside: over into it, as the planner changes lane for SimLingo (asks_change),
        # whatever SimLingo's line does; not while yielding, nor while the planner keeps to the lane (the change runs
        # into something), nor where that lane's path cannot be had
        self.route_change = 0
        self.route_fall_back = None
        self.route_taken = False  # the route goes on in the lane beside, and a car there holds the change off
        self.route_lane_ids = set()
        if lane is not None and not self.yielding:
            side = self.route.last_side = self.route.route_side(lane, frame)
            over = self.route.lane_path(frame, over=side) if side else None
            if over is not None:
                taken, self.route_fall_back = self._lane_taken(over, frame, ego.v)
                self.route_taken = taken and not self.lane_blocked
                if taken:
                    over = None  # not while a car is in that lane near the car: on the next plan, when it is clear
            # not where SimLingo goes over to that side itself along a line that can be driven: it does that better,
            # waiting on the traffic in the lane (SequentialLaneChange, routes 117-121: taken over, 4 of 5 struck or
            # stood beside a car); only where it does not ask, or its line goes nowhere (routes 94, 139), or in a long
            # junction, where SimLingo's line is matched to a junction lane from the car's own (routes 94, 128, 129)
            if side and self.intent.asks() == side and not _line_unusable(route) and not self.route.side_in_junction:
                over = None
            if over is not None and not (self.decision is not None and self.decision.keep_lane):
                self.route_change = side
                if self.route.side_in_junction:
                    self.route.forget_turn()  # the junction lane kept so far is the one being left
                return over, 0.0
        if lane is not None:
            s_now = lane.project(ego.x, ego.y)[0]
            points = [lane.project(float(x), float(-y)) for x, y in route]
            self.intent.update([p[0] - s_now for p in points], [p[1] for p in points])
            # the lane's path too while the planner is peeking past a blocker and going round from there: its
            # lanes, its room behind and the line it edges out to are the lane's, not those of a line that leaves it
            # (not inside a junction on a turn already taken: there the car's lane is the one straight on)
            # But SimLingo's line going nowhere (stopped, two points where it stands) says nothing of a turn ahead:
            # the junction lane the route takes, if there is a junction near (route 200, 30 Nov: SimLingo stopped
            # short of a junction the route turns right in, the path went straight on, and the car stood at the
            # entry facing the wrong way, the cars of the turn read as blockers)
            if _line_unusable(route) and not self.yielding and not (self.decision is not None and self.decision.keep_lane):
                turn = self.route.turn_path([], frame)
                if turn is not None:
                    self.on_turn = True
                    pts = simlingo_ref.path_points(route)
                    return turn, turn.project(*pts[-1])[0] if len(pts) else turn.project(0.0, 0.0)[0]
            if (not self.intent.manoeuvre or self.yielding or (self.decision is not None and self.decision.keep_lane)) and \
                    not self.route.in_turn(frame):
                return lane, points[-1][0]
        points = simlingo_ref.path_points(route)
        # a turn at a junction: the junction lane SimLingo's line follows, as the map has it (the same from plan to
        # plan, and the junction's geometry: where its other lanes cross and merge is read along it)
        turn = self.route.turn_path(points, frame)
        if turn is not None:
            self.on_turn = True
            return turn, turn.project(*points[-1])[0]
        return self.route.path(points, frame)

    def _close_up(self, scene, path, s_now):
        """Whether to close up on a stopped car ahead in the lane though SimLingo asks to stop (CLOSE_GAP): one at rest
        on the path (within 1.5 m of it) whose rear is CLOSE_GAP to CLOSE_RANGE ahead of the front, no stop line
        between (lines behind the car do not count), no pedestrian or bike near. Along the path, not in the car's
        frame: stopped at the end of a turn, the car points away from the lane it is waiting in."""
        gap = None
        for a in scene.actors:
            if not a.x:
                continue
            s, e = path.project(a.x[0], a.y[0])[:2]
            ahead = s - s_now
            if a.kind in (expertctl.Actor.Kind.walker, expertctl.Actor.Kind.bike) and -2.0 < ahead < 25.0 and abs(e) < 6.0:
                return False
            if a.kind == expertctl.Actor.Kind.vehicle and abs(e) < 1.5 and math.hypot(a.x[-1] - a.x[0], a.y[-1] - a.y[0]) < 1.0:
                rear = ahead - 0.5 * a.length - HALF_LENGTH
                if 0.0 < rear and (gap is None or rear < gap):
                    gap = rear
        if gap is None or not CLOSE_GAP < gap < CLOSE_RANGE:
            return False
        return not any(-1.0 < st.s - s_now < gap + HALF_LENGTH + 5.0 for st in scene.stops)

    def _lane_taken(self, lane, frame, v_ego):
        """Whether a vehicle in `lane` (a lane path, the car's frame) is too near to go over into it (ROUTE_GAP_BEHIND,
        ROUTE_GAP_AHEAD); and then the speed to fall back at (ROUTE_FALL_BACK under the slowest of those beside or
        ahead of the car), or None when only ones behind are. Routes 117 and 67 (29 Nov): over into the lane the route
        goes on in from the start, with a car coming up in it 8 m behind (and an ambulance 25 m behind), and struck."""
        s_now = lane.project(0.0, 0.0)[0]
        taken, cap = False, None
        self.route_lane_ids = set()  # the vehicles in that lane, near or not (a merge ahead of one of them is into it)
        self.lane_blocked = False  # taken by something standing in it, not traffic (no fork stop for that: it stays)
        for tr in self.actors.tracks.values():
            if not tr.history:
                continue
            _, x, y, _ = tr.history[-1]
            s, e = lane.project(*frame.to_car(x, y))[:2]
            if abs(e) >= 2.0:
                continue
            ds, v = s - s_now, tr.speed()
            # something standing in that lane ahead (a construction site's sign and cones, a parked car): not over into
            # it, round which the car has just come (route 161, 25 Dec: past the cones into the left lane, the route
            # on in the right one, over back into it behind the sign, and stood there)
            if (tr.kind == "object" or (tr.kind == "vehicle" and v < 0.5 and (getattr(tr, "mesh_car", False) or (tr.still_since is not None and getattr(tr, "parked_at", None) == tr.still_since)))) \
                    and -HALF_LENGTH < ds < ROUTE_BLOCKED_AHEAD:
                taken = self.lane_blocked = True
                continue
            if tr.kind not in ("vehicle", "bike"):
                continue
            self.route_lane_ids.add(tr.id)
            if ds < 0.0:
                near = ds > -(ROUTE_GAP_BEHIND + ROUTE_HEADWAY * v + ROUTE_CLOSING * max(0.0, v - v_ego))
            else:
                near = ds < ROUTE_GAP_AHEAD + ROUTE_CLOSING * max(0.0, v_ego - v)
            if near:
                taken = True
                if ds > -HALF_LENGTH - 2.0:  # beside or ahead
                    c = max(0.0, v - ROUTE_FALL_BACK)
                    cap = c if cap is None else min(cap, c)
        return taken, cap

    def _pressed(self, scene, path, s_now, v_ego):
        """A vehicle close behind in the car's lane (PRESSED_GAP), no slower than the car, and nothing else ahead
        within UNCAUSED_RANGE (as _nothing_ahead, that vehicle left out)."""
        behind = None
        for a in scene.actors:
            if a.kind != expertctl.Actor.Kind.vehicle or not a.x or a.parked or len(a.t) < 2:
                continue
            s, e = path.project(a.x[0], a.y[0])[:2]
            gap = (s_now - HALF_LENGTH) - (s + 0.5 * a.length)  # its front to the car's rear
            v = math.hypot(a.x[1] - a.x[0], a.y[1] - a.y[0]) / (a.t[1] - a.t[0])
            if abs(e) < 1.5 and -1.0 < gap < PRESSED_GAP[0] + PRESSED_GAP[1] * v and v > v_ego - 0.5 and v > 3.0:
                behind = a
                break
        if behind is None:
            return False
        rest = expertctl.Scene()
        rest.actors = [a for a in scene.actors if a is not behind]
        rest.stops = []
        return self._nothing_ahead(rest, path, s_now)

    def _nothing_ahead(self, scene, path, s_now):
        """No actor ahead within UNCAUSED_RANGE in or coming into the car's lane (within 3 m of the path, where it is or
        where it goes: not the oncoming traffic in the next lane, route 147). A stop line or sign ahead does not count:
        the planner stops there itself (its stops are the map's), and SimLingo waiting well short of one held the car
        for good (route 47, 30 Nov: at rest 10 m short of a stop sign for 30 s, nothing between)."""
        for a in scene.actors:
            if not a.x:
                continue
            # Something standing still (an object, a parked car) counts only where it is in the car's way: its near
            # side within UNCAUSED_STILL_REACH of the path. Route 30 (26 Dec): cones of a construction site 2.0-3.5 m
            # to the side, room beside them (no blocker), and SimLingo stopped short of them; the stop was never
            # dropped and the car stood the 30 s.
            # so too a vehicle at rest all along its prediction (route 47, 27 Dec: SimLingo's stop held 30 s by a car
            # standing 3.4 m to the side, within the 3 m a moving one is looked for in)
            at_rest = len(a.x) > 1 and abs(a.x[-1] - a.x[0]) < 0.3 and abs(a.y[-1] - a.y[0]) < 0.3
            still = a.kind == expertctl.Actor.Kind.object or a.parked or (UNCAUSED_REST_STILL and at_rest)
            for x, y in zip(a.x[::4], a.y[::4]):  # where it is and where it goes, every second
                s, e = path.project(x, y)[:2]
                reach = 0.5 * a.width + UNCAUSED_STILL_REACH if still else 3.0
                if -3.0 < s - s_now < UNCAUSED_RANGE and abs(e) < reach:
                    return False
        return True

    def _travel_speed(self, speed):
        """The speed the odometry carries the car on at: the speedometer's, signed while backing up."""
        return self.speed_signed if self.reversing else speed

    def _reverse(self):
        """Backing up as the planner asks (Decision.reverse: stopped to see past a blocker, it sees too little): the
        NMPC plans forwards only, so this is driven here, back along the lane (Decision.reverse_delta) at REVERSE_SPEED
        while it is asked for, then braked to rest. (steer, throttle, brake), or None when the plan is to be driven."""
        asked = self.decision.reverse > 0.3
        if asked and not self.reversing and abs(self.speed_signed) < 0.3:
            self.reversing = True
        if not self.reversing:
            return None
        if asked:
            steer = float(np.clip(self.decision.reverse_delta / self.actuation.gain(0.0), -1.0, 1.0))
            return steer, (REVERSE_THROTTLE if self.speed_signed > -REVERSE_SPEED else 0.0), 0.0
        if abs(self.speed_signed) < 0.1:
            self.reversing = False
        return 0.0, 0.0, 0.6

    def _plan_at(self, tau, i):
        return float(np.interp(tau, self.plan.times, self.plan.x[:, i]))

    @timing.timed("run_step.nmpc")
    def control_pid(self, imu, speed, t):
        """In place of SimLingo's PID: (steer, throttle, brake) from the NMPC on SimLingo's held path and speed, carried
        into the car's frame now. imu: accelerometer x, y, z, gyroscope x, y, z, compass."""
        if not self.started:
            self._start()
        route = simlingo_ref.carry(self.held[1], self.held_odometry.pose())
        self.odometry.update(self._travel_speed(speed), float(imu[-1]), DT)
        self.a_filtered += 0.3 * (float(imu[0]) - self.a_filtered)
        delta = self.actuation.delta_of(self.steer, speed)
        # the acceleration within the model's bounds: the MKZ's brake under 6.5 m/s reaches 20 m/s^2 (todo 2b), a
        # start no plan can be made from (route 4: every plan failed at rest after a stop)
        a_now = min(max(self.a_filtered, self.nmpc_options.a_min), self.nmpc_options.a_max)
        ego = expertctl.Ego(x=COM_AHEAD, y=0.0, psi=0.0, v=speed, a=a_now, delta=delta)  # in its own frame

        submitted = self.job is None and (self.plan is None or self.ticks % PLAN_EVERY == 0)
        timing.flag("planned", submitted)
        if submitted:
            with timing.stage("nmpc.path"):
                frame = frames.Frame.of(self.hero.get_transform())  # the world model's, to report in the car's frame
                path, s_simlingo = self._path(route, frame, ego)
            with timing.stage("nmpc.set_route"):  # the first: the solver's set-up (and compile, on a fresh cache)
                if self.planner is None:
                    options = expertctl.PlannerOptions()
                    # a trial (12 Nov): 5 m kept to oncoming traffic at the end of a pass, not 20. Route 4 sees
                    # 106 m from its peek and the pass needs 117 m with 20; ONCOMING_GAP=<m> sets another
                    options.oncoming_gap = float(os.environ.get("ONCOMING_GAP", 5.0))
                    # a trial (25 Nov): ASSUME_UNSEEN=0 overtakes on the traffic seen only, not also a car assumed at
                    # the edge of sight (PlannerOptions::assume_unseen)
                    options.assume_unseen = os.environ.get("ASSUME_UNSEEN", "1") != "0"
                    # a trial (12 Nov): expect a stream car the ego merges ahead of to brake at this [m/s^2]
                    options.merge_chaser_brake = float(os.environ.get("MERGE_CHASER_BRAKE", 0.0))
                    # a trial (13 Nov): kept between the ego's rear and a stream car it goes in ahead of [m] (core: 2).
                    # From rest 15 m back, route 8's gaps give 2.3-2.9 m at best
                    # a trial (13 Nov): turn into a stream without yielding to it; MERGE_IGNORE=1. Route 8: crept
                    # in at 1-3 m/s among the stream's cars (still kept clear of) and was hit (nomerge_r8)
                    options.ignore_mergers = os.environ.get("MERGE_IGNORE", "0") == "1"
                    # a trial (25 Dec): CROSS_BUFFER=<s> widens each crosser's window on the gap judged (core: 0,
                    # for route 10's stream); the left turns struck in the 25 Dec sweep (106 208 215 216 217)
                    if "CROSS_BUFFER" in os.environ:
                        options.cross_buffer = float(os.environ["CROSS_BUFFER"])
                    if "MERGE_GAP" in os.environ:
                        options.merge_gap = float(os.environ["MERGE_GAP"])
                    self.planner = expertctl.Planner(path, self.params, self.body, self.nmpc_options, options)
                    self.odometry.old_frame()
                else:
                    self.planner.set_route(path, expertctl.Pose(*self.odometry.old_frame()))
            s_now = path.project(ego.x, ego.y)[0]
            with timing.stage("nmpc.detect"):
                self.actors.detect(t)
            scene = expertctl.Scene()
            scene.t = t
            scene.ego = ego
            sign = self.hero.get_speed_limit() / 3.6  # a stand-in for reading the signs
            # the posted limit (27 Dec: PDM-Lite's table of each map's limits, at its 0.72 target ratio, is no longer
            # read where it is higher: it is Bench2Drive's expert's, not the road's)
            scene.v_max = max(1.0, sign, PDM_TARGET_RATIO * self._speed_limit() / 3.6) if SPEED_TABLE else max(1.0, sign)
            scene.v_traffic = max(1.0, sign)  # what the background traffic keeps to
            scene.v_ref_t, scene.v_ref = simlingo_ref.speed_reference(self.held[0], age=(self.step - self.held_step) * DT)
            stop = simlingo_ref.asks_to_stop(scene.v_ref_t, scene.v_ref)
            if self.yielding:
                # moving over for an emergency vehicle: SimLingo is not followed (its speed, its stop, its asking to
                # change lane); the lane to move to (_path, `avoid`), the limit and the planner's own leads, stops and
                # rules drive it. Route 69: its speed through the move had the car up to 11.8 m/s behind the car in
                # the lane it moved to
                scene.v_ref_t, scene.v_ref, stop = [], [], False
            if not self.intent.manoeuvre and not stop:  # the limit, for the actors and the rules to bring down
                scene.v_ref_t, scene.v_ref = [], []
            scene.line_s, scene.line_e = [0.0, path.length], [0.0, 0.0]  # SimLingo's path itself
            scene.asks_change = 0 if self.yielding else self.intent.asks()  # the side its line leaves the lane to
            if self.route_change:  # going over into the lane the route goes on in (_path)
                scene.asks_change = self.route_change
            # falling back to go over behind a car in that lane (_lane_taken); not while the planner is merging into
            # that lane ahead of a car of it, which needs the speed (route 118, 29 Nov: held to 6 m/s merging in ahead
            # of a car, and struck by it)
            # Only a merge ahead of a car of that lane: route 138 (25 Dec), merged onto the highway ahead of a car in
            # the car's own lane, the plan kept that merge's label 6 s on at 14 m/s past a stream at 8 m/s in the
            # lane the exit goes on in, never fell back, and drove past the exit (route_dev)
            # And only with a fork near ahead (a junction within FALL_BACK_FORK on the path), where the change cannot
            # wait: the sequential lane changes (routes 118 119 120, 26 Dec sweep), the route over one lane more on an
            # open road, fell back behind its stream in the middle of their own merge and were struck (3 of 5 lost);
            # the exits (94-140) had their fork 0-54 m ahead each time, those none within 130 m.
            merging = self.decision is not None and self.decision.label.startswith("merge") and \
                (_merge_id(self.decision.label) in getattr(self, "route_lane_ids", ()) or
                 not (self.route.side_in_junction or
                      self.route.junction_ahead(path, s_now, frame, look_ahead=FALL_BACK_FORK) is not None))
            # Nor to below ROUTE_FALL_BACK_MIN: from rest beside a stream the planner's own merge needs to get going
            # (route 119, 29 Nov: held at 0-1 m/s from the start, it never went)
            if self.route_fall_back is not None and not merging and ego.v > ROUTE_FALL_BACK_MIN:
                scene.v_max = min(scene.v_max, max(ROUTE_FALL_BACK_MIN, self.route_fall_back))
            with timing.stage("nmpc.lanes"):
                # going over into the route's lane: the band takes in the car's own lane up to where the change is done
                reach = max(CHANGE_REACH[0], CHANGE_REACH[1] * ego.v) if self.route_change else 0.0
                scene.lanes = self.route.lanes(path, frame, change_reach=reach)
            with timing.stage("nmpc.scene_actors"):
                scene.actors = self.actors.scene_actors(
                    t, frame, lambda x, y: self.route.ego_lanes(path, x, y),
                    # for a branch into the ego's lanes (JOIN_BRANCHES): only a point on the path itself
                    join_lanes=lambda x, y: self.route.ego_lanes(path, x, y) if abs(path.project(x, y)[1]) < JOIN_OFF else None)
            # an emergency vehicle ahead and not parked (waiting to cross, or crossing): approached at EV_CAUTION at
            # most. Bench2Drive's OppositeVehicleTakingPriority holds a fire truck or ambulance at the junction and
            # sends it across at 16.7 m/s once the car is 2.2 s or 12 m from where their paths meet; at 6-8 m/s the car
            # could neither stop short nor get across first (routes 14, 16, 47, 87, 29 Nov: struck).
            if not self.yielding and any(getattr(a, "emergency", False) and not a.parked and a.x and
                                         EV_AHEAD[0] < a.x[0] < EV_AHEAD[1] and abs(a.y[0]) < EV_AHEAD[1]
                                         for a in scene.actors):
                scene.v_max = min(scene.v_max, EV_CAUTION)
                self.ev_caution = True
            else:
                self.ev_caution = False
            with timing.stage("nmpc.stops"):
                scene.stops = self.route.stops(path, s_now, frame)
                # The route goes on in the lane beside, the change is held off by the traffic in it, and a junction
                # is ahead, where the lanes part: the car stops FORK_STOP short of it to wait for a gap, not on into
                # the other branch (routes 136 and 138, 30 Nov: beside an InterurbanActorFlow stream to the fork, on
                # into the lane straight on at 9-13 m/s, "deviated from the route", the routes scored 100 otherwise)
                # (off, 25 Dec: no route was won by it, 136 passing with it dropped, 138 failing with it held, and
                # HighwayExit 129, slowed to 2 m/s by it short of the exit, crossed late and left the route's lanes)
                if FORK_STOP_ON and self.route_taken and not self.route_change and not self.route.side_in_junction:
                    s_fork = self.route.junction_ahead(path, s_now, frame)
                    # (held with the front up to FORK_HOLD past it: stopped at it, the front reads just past it, and
                    # dropped there the car rolled on into the junction, route 138, 25 Dec)
                    # let go once the car has stood FORK_WAIT at it, until the fork is behind (no junction ahead)
                    if s_fork is None:
                        self.fork_rest, self.fork_let_go = None, False
                    elif ego.v < 0.3 and getattr(self, "fork_stop", None) is not None:
                        self.fork_rest = getattr(self, "fork_rest", None) or t
                        if t - self.fork_rest >= FORK_WAIT:
                            self.fork_let_go = True
                    elif ego.v >= 0.3:
                        self.fork_rest = None
                    waited = getattr(self, "fork_let_go", False)
                    if s_fork is not None and not waited and s_fork - FORK_STOP > s_now + HALF_LENGTH - FORK_HOLD:
                        # never behind the front: one there is broken already, and the planner went on through it
                        s_stop = max(s_fork - FORK_STOP, s_now + HALF_LENGTH + 0.2)
                        scene.stops = list(scene.stops) + [expertctl.StopLine(-2, expertctl.StopLine.Kind.fork, s_stop)]
                        self.fork_stop = round(s_fork - s_now, 1)
                    else:
                        self.fork_stop = None
                else:
                    self.fork_stop = None
            self.at_light = any(st.kind in (expertctl.StopLine.Kind.red_light, expertctl.StopLine.Kind.amber_light)
                                and st.s - s_now < LIGHT_NEAR for st in scene.stops)
            with timing.stage("nmpc.sight"):  # as far as the depth camera sees, and no further than cars are reported
                sides = self.sight.sides()
                for name in ("left", "right"):
                    seen = sides[name]
                    setattr(scene, "sight_" + name, math.inf if seen is None else min(seen[0], LOOK_RANGE))
            self.closing_up = bool(stop) and self._close_up(scene, path, s_now)
            self.pressed = scene.v_ref and ego.v > 3.0 and self._pressed(scene, path, s_now, ego.v)
            if self.pressed:  # SimLingo's slowing dropped: a car close behind, nothing ahead (PRESSED_GAP)
                scene.v_ref_t, scene.v_ref = [], []
            if self.closing_up:  # SimLingo's stop dropped: the limit, and the planner keeps the car behind the car
                scene.v_ref_t, scene.v_ref = [], []
            # SimLingo stopped for nothing the car can see, for STOP_UNCAUSED: its stop dropped too (route 147, 29 Nov:
            # from the start it asked for 0.3 m/s, the car held the brake and never moved, SimLingo never saw it move)
            # Once dropped, dropped while SimLingo still asks to stop, but at a crawl (UNCAUSED_V): what it stops for may
            # be something the car cannot see yet (route 147, 29 Nov: a pedestrian stepping out from behind a parked
            # van, struck at the limit).
            # (its stop going for under STOP_UNCAUSED_GAP does not start the wait again: route 164, 25 Dec, 9 m from the
            # route's end, SimLingo asked to stop for 30 s but let go for a plan every 15 s, and the car stood)
            if stop:
                self.stop_gone_since = None
            elif getattr(self, "stop_gone_since", None) is None:
                self.stop_gone_since = t
            if not stop and t - self.stop_gone_since >= STOP_UNCAUSED_GAP:
                self.uncaused_since, self.uncaused = None, False
            elif not stop:
                pass
            elif ego.v < 0.3 and self._nothing_ahead(scene, path, s_now):
                self.uncaused_since = t if self.uncaused_since is None else self.uncaused_since
                self.uncaused = self.uncaused or t - self.uncaused_since >= STOP_UNCAUSED
            elif not self.uncaused:  # moving, or something to stop for: the wait starts again
                self.uncaused_since = None
            if self.uncaused:
                scene.v_ref_t, scene.v_ref = [], []
                scene.v_max = min(scene.v_max, UNCAUSED_V)
            self.job = _Job(self.nmpc_thread.submit(self.planner.step, scene), self.ticks, t, scene, path, s_now,
                            s_simlingo, frame, route, [self.intent.manoeuvre, round(self.intent.side * self.intent.offset, 3), stop])
        job = None
        if self.job is not None and (self.plan is None or self.ticks - self.job.tick >= NMPC_LATENCY):
            job, self.job = self.job, None
            with timing.stage("nmpc.wait"):
                self.decision = job.future.result()
            timing.flag("solve_ms", round(1e3 * self.decision.wall_time, 2))
            self.hold.update(self.decision.plan, job.t)
            self.plan, self.t_plan = self.hold.plan, self.hold.t
            if self.live is not None:
                try:  # the view must never stop the driving
                    with timing.stage("nmpc.live"):
                        self.live.publish(live_view.snapshot(job.t, job.path, job.s_now, job.s_simlingo, job.scene,
                                                             self.decision))
                except Exception as e:  # noqa: BLE001
                    print(f"NMPC live view stopped: {e!r}", flush=True)
                    self.live = None
        self.ticks += 1

        since = t - self.t_plan
        a_ref = self._plan_at(since + 0.25, 4)  # the acceleration a lag ahead: the drivetrain takes that long
        delta_ref = self._plan_at(since + 0.15, 5)  # the steering's lag (scripts/identify_ego.py)
        # not a gentle start: at green on route 114 (a turn, the route's end 53 m on) each plan from rest made 0.08 m/s
        # by 1 s and 1.06 by 2 s; read as at rest, the brake was held, the next plan started from rest again, for good
        at_rest = self._plan_at(since, 3) < 0.2 and self._plan_at(since + 1.0, 3) < 0.2 and self._plan_at(since + 2.0, 3) < 0.5
        if speed < 0.3 and (at_rest or self.at_light):
            # planned at rest: the wheels stay where they are. Each plan at rest steers for the turn it will make
            # later, and turned in place plan after plan the wheels reached full lock (0.94 of 0.95 rad, route 10
            # waiting to turn left, pdmgap2_r10); a plan from there backs off while it unwinds them, the first steps
            # brake, and no gap judged clear was ever taken. At a red light too: half a metre short of the line each
            # plan creeps up to it (1.2 m/s, at rest again by 1 s), not `at_rest` on one tick in four, and on those
            # the wheels turned on, to 0.91 rad in 6 s; at green no plan got off the line (route 114, r114_wait).
            # Not every slow plan: route 4's creep forward to peek past the works, under 1 m/s, needs its steering
            delta_ref = self.delta_command
        delta_ref = self.delta_command = rate_limited(delta_ref, self.delta_command, self.params.delta_rate_max, DT)
        if at_rest:
            a_ref = min(a_ref, -1.0)  # planned at rest: hold the brake
        if at_rest or self._plan_at(since + 0.5, 3) < speed + LAUNCH_END:
            self.launching = False
        elif speed < LAUNCH_FROM and self._plan_at(since + 1.0, 3) > speed + LAUNCH_GAIN:
            self.launching = True
        if self.launching:
            a_ref = max(a_ref, 2.0 * self.params.a_drive(speed))  # beyond the throttle map: 1.0
        a_ref = min(a_ref, self.hold.a_limit(t))
        throttle, brake, steer = self.actuation.command(a_ref, delta_ref, speed, self.a_filtered)
        if self.decision.emergency_stop and speed > 0.1:
            # a gap gone across has shut and only the car's hard stop stops it short of their path (the plans brake
            # at a_min only, 4.6 m/s^2; the car does ~7.7): in full, as PDM-Lite brakes (crossing.cpp cross_hard_decel)
            throttle, brake = 0.0, 1.0
            self.launching = False
        backing = self._reverse()
        if backing is not None:
            steer, throttle, brake = backing
            self.delta_command = 0.0
        self.steer = steer
        if self.log_file is not None:
            row = {"t": round(t, 3), "v": speed, "a": self.a_filtered, "a_ref": a_ref, "delta_ref": delta_ref,
                   "throttle": throttle, "brake": brake, "steer": steer, "label": self.decision.label,
                   "step_ms": 1e3 * self.decision.wall_time if job else 0.0, "success": self.decision.plan.success,
                   "holding": self.hold.failed_since is not None, "reverse": self.reversing, "route_change": self.route_change, "fork_stop": getattr(self, "fork_stop", None), "fall_back": self.route_fall_back, "ev_caution": getattr(self, "ev_caution", False), "pressed": bool(getattr(self, "pressed", False)), "route_side": [getattr(self.route, "last_side", 0), round(getattr(self.route, "junction_size", 0.0), 1)], "on_turn": getattr(self, "on_turn", False),
                   "n_actors": len(self.actors.tracks), "notes": list(self.decision.notes) if job else [],
                   "yielding": self.yielding, "closing_up": getattr(self, "closing_up", False),
                   "emergency": bool(self.decision.emergency_stop)}
            true = frames.Frame.of(self.hero.get_transform())
            row["pose"] = [round(true.x, 3), round(true.y, 3), round(true.psi, 5)]  # for the video and analysis only
            row["held"] = [self.held_step, *(round(v, 3) for v in self.held_odometry.pose())]
            if job:  # a new plan: the scene it was made from, at its time (t_plan)
                # each candidate: label, solved, largest slack but the headway's, how far it gets [m], score, each slack
                row["candidates"] = [[c.label, bool(c.plan.success), round(float(max(c.plan.slack_max[:-1])), 3),
                                      round(float(c.plan.x[-1][0] - c.plan.x[0][0]), 1), round(float(c.score), 1),
                                      [round(float(v), 2) for v in c.plan.slack_max]]  # by group (UrbanNMPC.groups)
                                     for c in self.decision.candidates]
                # the chosen plan's speed and acceleration at each step, and what its candidate asked for: the speed
                # (v_ref, every 0.5 s), its v_max, and its gates (s from the car now, t_to): to see what holds a plan
                pl = self.decision.plan
                row["plan_tva"] = [[round(float(t), 2), round(float(x[3]), 2), round(float(x[4]), 2)]
                                   for t, x in zip(pl.times, pl.x)]
                for c in self.decision.candidates:
                    if c.label == self.decision.label:
                        pr = c.problem
                        vt, vr = list(pr.v_ref_t), list(pr.v_ref)
                        row["asked"] = {"v_max": round(float(pr.v_max), 2),
                                        "v_ref": [[round(t, 1), round(v, 2)] for t, v in zip(vt, vr)][::5],
                                        "gates": [[round(g.s - job.s_now, 1), round(g.t_from, 2),
                                                   round(g.t_to, 2) if math.isfinite(g.t_to) else None, bool(g.before)]
                                                  for g in pr.gates],
                                        "leads": [[round(l.s_rear[0] - job.s_now, 1), round(l.s_rear[-1] - job.s_now, 1)]
                                                  for l in pr.leads if l.s_rear]}
                        self.problem_file.write(json.dumps(_problem_record(job.t, pr, job.path, self.decision)) + "\n")
                self.scene_file.write(json.dumps(_scene_record(job.t, job.scene, job.path)) + "\n")
                row.update(self._describe(job.scene, job.path, job.s_now, job.s_simlingo))
                row.update(self._geometry(job))
            self.log_file.write(json.dumps(row) + "\n")
        return steer, throttle, brake

    @timing.timed("nmpc.describe")
    def _describe(self, scene, path, s_now, s_simlingo):
        """The plan's scene as the log keeps it: each actor's position along the path, the lane band at the car, the
        stops, how far SimLingo's part of the path reaches; and how far the plan departs from what SimLingo asked
        for (the largest offset from its path over 2 s, the speed less the one asked for at 1 s)."""
        actors = []
        for a in scene.actors:
            s, e = path.project(a.x[0], a.y[0])
            actors.append([a.id, str(a.kind).split(".")[-1], bool(a.parked), round(s - s_now, 1), round(e, 2),
                           round(a.length, 1), round(a.width, 1), round(math.hypot(a.x[-1] - a.x[0], a.y[-1] - a.y[0]), 1),
                           bool(a.stays_out)])
        lane = next((l for l in scene.lanes if l.s_from <= s_now < l.s_to), scene.lanes[-1])
        plan = self.decision.plan  # the one just solved, on this path, though it may not be the one driven
        early = np.asarray(plan.times) <= 2.0
        dv = float(np.interp(1.0, plan.times, plan.x[:, 3])) - float(np.interp(1.0, scene.v_ref_t, scene.v_ref)) if scene.v_ref else 0.0
        return {"scene": {"actors": actors, "lane": [round(lane.lo, 2), round(lane.hi, 2), round(lane.left_width, 2), round(lane.right_width, 2),
                                   bool(lane.left_oncoming), bool(lane.right_oncoming),
                                   round(max(lane.lo, lane.way_lo), 2), round(min(lane.hi, lane.way_hi), 2)],
                          "stops": [[str(st.kind).split(".")[-1], round(st.s - s_now, 1)] for st in scene.stops],
                          "simlingo_reach": round(s_simlingo - s_now, 1),
                          "sight": [round(v, 1) if math.isfinite(v) else None for v in (scene.sight_left, scene.sight_right)]},
                "override": [round(float(np.max(np.abs(plan.x[early, 1]))), 3), round(dv, 3)]}

    def _geometry(self, job):
        """The plan's lines for the video and analysis, in the car's frame (y left) at the true pose `frame`: SimLingo's
        path carried there, the path the NMPC got (from 15 m behind, every metre, 40 m ahead), its plan; and each
        prediction as SimLingo made it (y right), once."""
        pose = [job.frame.x, job.frame.y, job.frame.psi]
        q = [job.path.pose(float(s)) for s in np.arange(max(0.0, job.s_now - 15.0), min(job.path.length, job.s_now + 40.0), 1.0)]
        plan = [job.path.pose(float(s), float(e)) for s, e in self.decision.plan.x[:, :2]]
        row = {"frame": [round(float(v), 3) for v in pose[:2]] + [round(float(pose[2]), 5)],
               "simlingo": np.round(np.asarray(job.route) * [1.0, -1.0], 3).tolist(),
               "path": [[round(p.x, 3), round(p.y, 3)] for p in q],
               "plan_xy": [[round(p.x, 3), round(p.y, 3)] for p in plan], "s_now": round(job.s_now, 3),
               "intent": job.intent}
        if self.held_step != self.logged_step:
            self.logged_step = self.held_step
            row["prediction"] = {"step": self.held_step, "route": np.round(self.held[1], 3).tolist(),
                                 "speed_wps": None if self.held[0] is None else np.round(self.held[0], 3).tolist()}
        return row

    def _write_metric_info(self):
        with open(f"{self.save_path_metric}/metric_info.json", "w") as f:
            json.dump(self.metric_info, f, indent=4)

    def destroy(self, results=None):
        if getattr(self, "sight", None) is not None:
            self.sight.destroy()
            self.sight = None
        if getattr(self, "metric_info", None):
            self._write_metric_info()
        if self.log_file is not None:
            self.log_file.close()
            self.log_file = None
            self.problem_file.close()
            self.scene_file.close()
        if self.live is not None:
            self.live.close()
            self.live = None
        self.started = False
        self.nmpc_thread.shutdown(wait=True)
        self.worker.close()
        try:
            super().destroy(results)
        except AttributeError:  # LingoAgent.destroy reads cfg.data_module.encoder, which its config lacks
            pass
