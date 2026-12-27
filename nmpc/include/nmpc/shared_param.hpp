// The parameters shared by the NMPC (nmpc/) and the middle layer (middle_layer/): the car (its body and the vehicle
// parameters it is planned with), and every tunable of each part, in one place:
//
//   PerceptionOptions   the middle layer: what is looked at and how it is classified (middle_layer/perception)
//   NmpcOptions         the optimisation: horizon, limits, weights, solver (framework.hpp)
//   ConstraintOptions   the manoeuvres: crossers, blockers, overtakes, stops (constraint/)
//   PlannerOptions      the choice between the candidates (planner.hpp)
//
// ConstraintOptions extends PerceptionOptions (the constraints use its look-ahead and margins) and PlannerOptions
// extends ConstraintOptions, so one PlannerOptions carries everything above the optimisation (Python:
// expertctl.PlannerOptions).
#pragma once

#include <limits>
#include <string>
#include <vector>

namespace ex {

constexpr double INF = std::numeric_limits<double>::infinity();

// ---- the car

// Size of the ego car's body, for the corridor and clearance constraints; the defaults are the MKZ's
// (docs/vehicle_parameters.md).
struct Body {
    double length = 4.89;  // [m]
    double width = 1.84;  // [m]
    double cg_to_center = 0.31;  // centre of gravity ahead of the body centre [m]
};

// The defaults are CARLA 0.9.15's vehicle.lincoln.mkz_2020, Bench2Drive's ego (config/vehicles/mkz2020.json,
// with where each value comes from: docs/vehicle_parameters.md).
struct VehicleParams {
    double m = 1696.0;  // mass [kg]
    double a = 1.172;  // centre of gravity to front axle [m]
    double b = 1.689;  // centre of gravity to rear axle [m]
    double F_brake_max = 13000.0;  // peak brake force [N]
    double delta_max = 0.95;  // road-wheel angle limit [rad]
    double delta_rate_max = 0.6;  // steering rate limit [rad/s]
    double g = 9.81;  // [m/s^2]
    // The strongest drive acceleration against speed (full throttle, measured): linear between the speeds, held
    // beyond them. The file's "tables": {"a_drive_max": {"speed": [...], "value": [...]}}.
    std::vector<double> a_drive_speed = {0.0, 2.5, 5.0, 7.5, 10.0, 12.5, 15.0, 17.5, 20.0, 22.5, 25.0};  // [m/s]
    std::vector<double> a_drive_max = {5.427, 6.291, 6.8, 5.173, 4.6, 3.831, 3.431, 2.957, 2.902, 2.629, 2.102};  // [m/s^2]

    double a_drive(double v) const;  // the table at speed v [m/s^2]

    // Read from a JSON file of the form {"vehicle": {"parameters": {"m": {"value": ...}, ...}}}; every field above
    // must be present.
    static VehicleParams from_file(const std::string& path);

    double L() const { return a + b; }  // wheelbase [m]

    struct Field {
        const char* name;
        double VehicleParams::* member;
    };
    static const std::vector<Field>& fields();
};

// ---- the middle layer

struct PerceptionOptions {
    double look_ahead = 80.0;  // actors and stops further along the route than this are left out [m]
    // A parked car or an object is in the lane (a blocker, or a lead) only if it reaches this far into it; one
    // that only grazes the lane is kept clear of as a mover, by nudging within the lane. Without it a car parked
    // beside the lane, its box tilted a little against a wobbling path (SimLingo's), blocks the lane.
    double blocker_overlap = 0.3;  // [m]
    // Kept to parked cars and objects instead of the NMPC's margin, without the growth with prediction time a
    // moving actor's clearance has: nothing about where they will be is uncertain. With the NMPC's 0.5 m and the
    // circles' cover, a car parked beside a 2.9 m lane (2.65 m off the path) could not be driven past at all
    // (Bench2Drive route 0).
    double static_margin = 0.2;  // [m]
    // A car parked beside the lane may open its door into it: its front door, open this far out from its side, is
    // kept clear of as well. Bench2Drive routes 74 and 76 (VehicleOpensDoorTwoWays): the door opens once the ego is
    // 3 s away; driven past 1.0 m off the car's side, the ego hit it at 8-10 m/s.
    // (off, 27 Dec: only for a car parked on its own, door_alone, which matched Bench2Drive's door scenario and no
    // street; on every parked car beside the lane it narrowed rows of them shut, route 7)
    double door_reach = 0.0;  // [m] (was 1.1)
    // Only for a car parked on its own: no other parked car this near it (the door car of routes 74-76 had none
    // within 99 m; parked rows are 5.5 m apart).
    double door_alone = 15.0;  // [m]
};

// ---- the optimisation

struct NmpcOptions {
    double horizon = 5.0;  // [s]
    double h = 0.2;  // step [s]
    double h_fine = 0.1;  // step for the first `fine` seconds [s]
    double fine = 1.0;  // [s]
    int n_movers = 8;  // mover slots, the nearest to the plan filled
    double margin = 0.5;  // clearance kept to movers [m]
    double edge_margin = 0.15;  // kept between the body and the corridor's edges [m]
    // Behind a lead: never closer than gap_min (a hard constraint, as for any obstacle). The spacing kept,
    // gap + time_gap v, is asked for through the speed (the speed asked for tapers to it), and at the end of
    // the horizon room to stop behind the lead is softer (w_headway): a cut-in can take spacing away, and
    // braking hard to restore it at once is worse than restoring it over a few seconds.
    double gap_min = 0.5;  // [m]
    double gap = 3.0;  // standstill gap to a lead [m]
    double time_gap = 1.0;  // [s]
    // At the end of the horizon the car must be able to stop behind a stop gate, and behind a lead were it to
    // brake, at this deceleration: without it a plan reaching the line just as the horizon ends never brakes.
    double a_stop = 4.0;  // [m/s^2]
    // The speed asked for tapers to standstill at stop gates and behind leads along sqrt(2 a_ref d), d the
    // distance left: asked for the speed limit right up to them, a quadratic speed cost would rather creep
    // towards a stop over the whole horizon than drive up to it and wait (a convex cost spreads the distance).
    double a_ref = 2.0;  // [m/s^2]
    // and in bends to the speed that takes them at this lateral acceleration (grip allows more, comfort less)
    double a_lat_ref = 3.0;  // [m/s^2]
    // The strongest acceleration, 0.5 g [m/s^2]; less where the vehicle cannot give it at the speed (its
    // a_drive_max table), taken at the speed at the start of each solve and held over the horizon
    double a_max = 0.5 * 9.81;
    // The strongest braking the plans may ask for [m/s^2]; NaN: min(F_brake_max / m, mu g). The MKZ brakes at about
    // 7.7 m/s^2 on dry asphalt (docs/vehicle_parameters.md); the limit set for the car is 4.6 (10 Nov).
    double a_min = -4.6;
    double jerk_max = 15.0;  // [m/s^3]
    // friction the plans may use off junctions (in them, junction_mu). The MKZ holds 18-20.6 m/s^2 in CARLA
    // (scripts/identify_grip.py, 14 Nov), but at 1.6 (0.8 of it) the offline overtakes and merges swerved at up to
    // 14.7 m/s^2 and left the road (parked_car_overtake@local, asked_overtake_*@local, merge_into_stream; 15 Nov); 0.9,
    // about a real car on a dry road, as before
    double mu = 0.9;
    // in a junction (bend speeds, and the friction circle of a plan that reaches one): 0.9 of what the MKZ holds at
    // 10 m/s in CARLA (18.1 m/s^2), as PDM-Lite turns left across route 10's stream at 10 m/s, up to 18 m/s^2 (15 Nov:
    // at mu 1.6 the corner, radius ~5.1 m, was 8.9 m/s and the car braked in it in front of the car it crossed ahead of)
    // (24 Dec: at 1.0, which kept routes 13, 86 and 88 off the cars stopped beside their turns, the left turns across a
    // stream flipped between merge and cross every plan and stood: routes 45, 104, 214, which pass at 1.8)
    double junction_mu = 1.8;
    double w_speed = 1.0;
    double w_lane = 3.0;
    double w_heading = 1.0;
    double w_accel = 0.5;
    double w_jerk = 0.05;
    double w_rate = 20.0;
    double w_lat = 0.3;  // lateral acceleration
    double w_headway = 1e2;
    double w_slack = 1e5;  // high enough that no violation is cheaper than braking to a stop from the speed limit
    double tol = 1e-3;
    // Stop once the iterate has been within acceptable_tol for acceptable_iter iterations in a row. Near
    // standstill the dual infeasibility crawls down long after the plan has stopped changing.
    double acceptable_tol = 1e-1;
    int acceptable_iter = 3;
    int max_iter = 100;
    // Compile the problem's functions to native code (with the system's C compiler): about half the time per
    // iteration, but over a minute to build. With a cache directory the compiled solver is saved there, keyed by
    // everything the problem depends on, and loaded by later instances and processes instead of compiled again.
    bool jit = false;
    std::string cache_dir;
    bool warm_start = true;  // start from the previous plan shifted; false: from the state carried on at its speed
};

// ---- the manoeuvres

struct ConstraintOptions : PerceptionOptions {
    int pool = 4;  // NMPC instances, the most candidates solved at once
    double gate_margin = 1.0;  // kept between the ego's body and a crosser's [m]
    double gate_buffer = 1.0;  // a crosser's window widened by this much either side [s]
    // Going across a stream between two of its cars (constraint/crossing.cpp: cross), on the drive the gap is judged
    // on: each car's window widened by this much either side, not gate_buffer. PDM-Lite keeps only its boxes grown
    // (x1.2-1.5 the other's length, x1.3 its own when moving), some 0.1-0.25 s at 10 m/s; with 1 s either side no gap
    // of route 10's stream (10 m/s, clear 0.7-1.5 s at the crossing) was ever left
    // (13 Nov: 0.1; the stream's cars keep their speed, and its gaps, free 1.0-1.9 s at the line, take the ego ~2.6 s)
    double cross_buffer = 0.0;  // [s] (14 Nov: 0, as PDM-Lite, with cross_forecast; was 0.1)
    // A gap is judged against the crossers' next cross_forecast only, as PDM-Lite judges its hazards on 2 s rolled
    // forward (a car further off is judged again each plan, until the ego cannot stop short: in_already). INF: all
    // of the prediction. Route 10: from 8 m short of the oncoming lane, which has a car every ~1.6 s, no gap judged
    // on the full prediction was ever clear (standhold_r10); PDM-Lite went after 3 cars.
    double cross_forecast = 2.0;  // [s]
    // Across a stream the drive is PDM-Lite's: full throttle up to the limit, held through the junction, never above
    // what the bend allows (no braking in it); turning, at most PDM-Lite's max_speed_in_junction
    double cross_speed_max = 64.0 / 3.6;  // [m/s]
    // Waiting for a gap the ego comes up to the furthest point where its body stays this far clear of every crosser's
    // box at every moment predicted, and waits there: nearer the lane it crosses, the crossing takes less time [m]
    double cross_wait_margin = 0.5;
    // Whether the ego can still stop short of the crossers' path (else it is committed to the gap it chose) is judged
    // on the car's own hard stop, not the plans' braking limit (a_min, 4.6): this deceleration after this lag. Where
    // only that stop makes it, the planner asks for it (Decision::emergency_stop) and the agent brakes in full, as
    // PDM-Lite does. 220 sweep, OppositeVehicleRunningRedLight 43 and 194: a firetruck seen late at 17 m/s, the ego
    // committed at "stops 9.1 m on, clear to 8.6 m on" and "6.1 / 4.5" at 4.6 m/s^2, and was struck. The MKZ stops
    // at about 7.7 m/s^2 (docs/vehicle_parameters.md).
    double cross_hard_decel = 7.0;  // [m/s^2]
    double cross_hard_lag = 0.2;  // [s]
    // A crosser slower than this now (a car inching up to its stop line) counts only over the next cross_slow_horizon:
    // whether it then stops or goes is not known, and it is judged again each plan. PDM-Lite, 2 s ahead from their
    // controls, saw route 10's cross-road queue brake; predicted 8 s on at its creep, it shut most of the stream's gaps.
    double cross_slow_speed = 5.0;  // [m/s] (route 10's queue crept at up to 4.4 m/s after its stop)
    double cross_slow_horizon = 2.5;  // [s]
    // but a pedestrian or a bike, slower than that by nature, over this much: route 147 (30 Nov), DynamicObjectCrossing
    // at 16.8 m/s, the walker stepping off the kerb was due on the path in 2.6 s, unseen one plan longer at 2.5 s, and
    // the stop begun at 16.35 s struck it at 6.9 m/s (24 Dec)
    double cross_walker_horizon = 4.0;  // [s]
    // and is on the ego's path where its body comes within this of the ego's sides (the ego on the path) [m]
    double cross_side = 0.5;
    // The corridor is the lane's band and this much either side where the band has no road edges (a junction, where
    // no lines are painted, or where the nearest lane crosses the path): a car takes a turn wider or tighter than the
    // lane's centre. With the lane alone (route 8's right turn: +-1.4 m) the car's ends had +-0.23 m to follow the
    // bend, and the NMPC slowed to 2-3 m/s to keep in it; 0.3 m more let the same plans (replaylog_r8) go to 7-8 m/s.
    // Only the corridor: the band the actors are classified on stays the lane (on it, route 10's oncoming lane beside
    // the band overlapped it, and the cars in it were crossers all along the approach).
    double junction_slack = 0.4;  // [m]
    // and on the inside of a bend in a junction (curvature over 0.02 1/m) this much more, as PDM-Lite's lateral
    // controller, looking ahead, turns in before the arc and cuts it (15 Nov, route 10's left at kappa 0.2: held to
    // the lane the plan turned in late, 6.8 m/s at the corner and grip-bound catching up; 0.5 m more, 8.5 m/s and
    // 10 m/s^2, the steering rate no longer binding)
    double junction_cut = 0.5;  // [m]
    double blocker_range = 40.0;  // a blocker nearer than this may be overtaken [m]
    // kept to oncoming traffic when overtaking [m] (29 Nov: 20 to 14, with oncoming_accel: replayed on the two-way
    // routes' logs against what the opposite flow then did, no pass begun would have met a car nearer than 6 m)
    double oncoming_gap = 14.0;
    // An oncoming car slower than the limit is also checked as speeding up at this rate (0: not), as OppositeActorFlow's
    // cars do from rest at its source (about 3 m/s^2 to 9 m/s, routes 4 and 177) [m/s^2]
    double oncoming_accel = 3.0;
    // Whether a way round through an oncoming lane also waits for a car the ego cannot see, at the limit from the edge
    // of sight (overtake.cpp unseen_traffic). Off, only the traffic seen holds it, as PDM-Lite (privileged) judges it:
    // in the 220-route sweep (25 Nov) this held the two-way overtakes in 150 of the 185 plans PDM-Lite would have gone.
    bool assume_unseen = true;
    // and that car brakes for the car once it can see it (overtake.cpp): after this long, at this deceleration (0: it
    // does not brake), to stop this far short of the car's front. OppositeActorFlow's BasicAgents brake at 0.5 (about
    // 4 m/s^2), every tick. Replaying the planner on 50 logged stands (routes 4, 5, 36, 38, 70, 170, 172, 174, 176-178,
    // 29 Nov) against what the flow then did: 1 s and 3 m/s^2 went 24 times, route 4 in 2 of 5; 0.5 s and 4 m/s^2 went
    // 28 times, route 4 in all 5 at the first safe moment, none unsafe.
    // (27 Dec: a driver's 1 s and 3 m/s^2, not the 0.5 s and 4 m/s^2 of Bench2Drive's BasicAgents)
    double unseen_react = 1.0;  // [s]
    double unseen_decel = 3.0;  // [m/s^2]
    double unseen_gap = 6.0;  // [m]
    // an oncoming lane inside the band (SimLingo's path changing into it) counts as one to go round through when at
    // least this much of the band is oncoming on that side [m]
    double min_borrow_width = 2.5;
    // Into a lane, traffic going the car's way there must stay this far behind its rear, judged over merge_time
    // (the time to move over; after that the car is in the lane, ahead of it). Traffic ahead is followed.
    double lane_gap = 3.0;  // [m]
    double merge_time = 4.0;  // [s]
    // SimLingo asking to go round a blocker that is not clear to go round: the car stops at once, at this
    // deceleration, where it is, not up behind the blocker: the further back, the further past it the car sees
    // down the lane it would go into, and the more room it has to pull out from rest.
    double view_stop_decel = 3.0;  // [m/s^2]
    // after this long at the speed now: the plan is driven a tick late and the brake builds up (on route 4 a stop
    // judged at 3 m/s^2 from the first instant asked for 6, which the MKZ's brake under 6.5 m/s turned into 20)
    double view_stop_delay = 0.5;  // [s]
    // Out in another lane round a blocker the car may go this much over the limit, to be out of that lane sooner
    // (the pass is judged at that speed too); back in its lane it comes down to the limit at the speed cost's pace.
    double overtake_over_limit = 20.0 / 3.6;  // [m/s]
    // Peeking: stopped to see (view_stop) and the lane to go into is not seen far enough, the car backs up to
    // `peek_back` further from the blocker (never nearer than `peek_rear_gap` to anything behind it; the agent drives
    // this, the NMPC does not reverse), then comes forward `peek_run` at `peek_speed` over to that side of its lane,
    // its body's edge margin `peek_over` past the lane's edge, and waits there: a blocker hides less of the lane
    // beyond from further back and from nearer that side. Never nearer the blocker, or a car followed, than
    // `peek_min_gap`, and forward no further than it backed up (route 6: with a car behind it there was no backing
    // up, and 8 m forward took it to 3 m behind the car ahead, with no room left to pull out). A car left out of
    // its lane by a way round that was withdrawn is brought back the same way: backed up along the lane, or, with
    // no room behind, forward `peek_run` to straighten.
    double peek_back = 12.0;  // [m] (route 4: sight grew about 4 m for each metre further back, the pass 1 m)
    double peek_run = 8.0;  // [m] (in CARLA the car moved over 0.15 m in the first 2.5 m)
    double peek_over = 0.3;  // [m]
    double peek_min_gap = 10.0;  // [m] (29 Nov: from 8 m off the way round from rest broke its corridor past the blocker's corner, routes 172 and 176)
    double peek_rear_gap = 1.5;  // [m]
    double peek_speed = 2.0;  // [m/s]
    // Merging into a stream (constraint/merge): the ego goes in behind one car and ahead of the next when, driven
    // as hard as it can out of the bend, its rear stays `merge_gap` ahead of that next car's front (and its front
    // `merge_lead_gap` behind the rear of the one before) for as long as the two are predicted; it enters no
    // sooner than `merge_lag` after the car it follows. It may match the stream's speed, up to
    // `overtake_over_limit` above the limit: the stream's cars do not slow for it.
    double merge_gap = 2.0;  // [m] (13 Nov: 2, as the NMPC keeps behind a chaser, framework.cpp pass_profile)
    double merge_lead_gap = 1.0;  // [m] (13 Nov: 1, close behind it at its speed; was 2)
    double merge_lag = 0.0;  // [s] (13 Nov: 0, the 1 m behind it is what keeps them apart; was 0.2)
    double ev_stop_margin = 2.0;  // [m] the ego's front stops this far short of an emergency vehicle's way in (merge.cpp)
    // Waiting for the stream the ego stays this far back from where it comes in, as far as it can: from rest at
    // the entry the car behind in the stream closes 17 m while the ego gets up to its 13 m/s, with this run-up 1 m.
    double merge_run_up = 15.0;  // [m]
    // and takes the bend into the stream at this lateral acceleration, not the comfortable a_lat_ref: the faster it
    // comes out of the bend the less the car behind closes on it (route 8: 9 m at 3 m/s^2 round a 6 m bend)
    double merge_a_lat = 8.5;  // [m/s^2] (13 Nov: 8.5, within mu g (then 8.8, now 15.7); PDM-Lite takes route 8's bend at 10-18; was 6)
    // Going in ahead of a car, expect it to brake at this from when the ego is in its lane (0: it does not slow,
    // the default; Bench2Drive's streams do not, until they hit something). A trial setting, 12 Nov.
    double merge_chaser_brake = 0.0;  // [m/s^2]
    // Turn into the lane without waiting for or fitting between cars coming down it from a side road (Percept::
    // mergers, and those joining behind): once the stop line allows, the ego goes. A car of the stream already in
    // the lane ahead is still followed. Chosen 13 Nov for route 8 (turn right on green, the stream not yielded to);
    // the stream's cars do not slow for the ego.
    bool ignore_mergers = false;
    double stop_hold = 1.0;  // [s] at a stop sign
    double stop_sign_reach = 3.0;  // [m] the car's centre this near a stop sign's trigger area's centre to hold there (Bench2Drive: 4)
    double dilemma_decel = 4.6;  // a light turning red that needs more than this to stop for is driven through [m/s^2]
                                 // (no more than the braking limit, -a_min: a stop needing more cannot be made)
};

// ---- the choice

struct PlannerOptions : ConstraintOptions {
    double pass_progress = 5.0;  // a clear overtake is taken over a candidate that gets less far than it by this [m]
    double hysteresis = 0.9;  // the last choice's score is multiplied by this
    double w_out_of_lane = 0.2;  // on the squared distance from the ego lane's centre, in the score
    double pass_penalty = 300.0;  // added to the score for each crosser gone ahead of
    double slack_ok = 0.05;  // a candidate with any slack above this is only chosen when none is within it
    // A plan chosen though it runs into something (the corridor or the movers: slack beyond this)
    // while waiting was given up (base hopeless) is weighed against waiting after all: base is solved then and
    // driven if it is clean (slack_wait). 220 sweep: merges into a car alongside (121, 140: 1-5 m), a way round begun 3.7 m
    // behind a car stopped in the lane (152, 188: 1 m into it), each driven because base was hopeless
    double slack_contact = 0.5;  // [m]
    // Waiting is clean when it runs into nothing and stops short of the gates ahead, within this (corridor, movers,
    // ahead). Not clean on routes 1, 69 (0.3-0.9 m into the car alongside either way) and 120 (4-7 m past the merge's
    // entry); clean on 121, 152, 164, 188 (0.0-0.3 m)
    double slack_wait = 0.3;  // [m]
    // SimLingo's line asks to change lane and base, driven along it, runs into something beyond slack_contact: the
    // lane's own path for this long (Decision::keep_lane), the lane change called off (route 140)
    double hold_lane = 1.5;  // [s]
    double hold_lane_min_speed = 2.0;  // [m/s] not from rest (route 191: pulling out of a parking space)
};

}  // namespace ex
