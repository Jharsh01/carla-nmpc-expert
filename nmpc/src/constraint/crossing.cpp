#include "nmpc/constraint/crossing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "nmpc/constraint/follow.hpp"
#include "nmpc/constraint/merge.hpp"
#include "nmpc/constraint/overtake.hpp"
#include "nmpc/constraint/turn.hpp"
#include "perception/lanes.hpp"
#include "nmpc/stage.hpp"

namespace ex {

Gate yield_gate(const Crosser& c, const ConstraintOptions& opt) {
    return Gate{c.s_lo - opt.gate_margin, std::max(0.0, c.t_in - opt.gate_buffer), c.t_out + opt.gate_buffer, true};
}

Gate pass_gate(const Crosser& c, const ConstraintOptions& opt) {
    return Gate{c.s_hi + opt.gate_margin, std::max(0.0, c.t_in - opt.gate_buffer), c.t_out + opt.gate_buffer, false};
}

bool can_pass(const Crosser& c, const Percept& p, double v_max, const VehicleParams& params, const NmpcOptions& nmpc,
              const ConstraintOptions& opt) {
    const double t_by = c.t_in - opt.gate_buffer;
    const double need = c.s_hi + opt.gate_margin - p.rear0;
    const double reach = drive(p.v0, std::max(p.v0, v_max), nmpc.a_max, params).at(t_by);
    return t_by > 0.0 && reach >= need;
}

namespace {

// A box in the plane: centre, half length and width, heading.
struct Box {
    double x, y, hl, hw, psi;
};

bool overlap(const Box& a, const Box& b) {  // separating axes
    const double ax[2][2] = {{std::cos(a.psi), std::sin(a.psi)}, {-std::sin(a.psi), std::cos(a.psi)}};
    const double bx[2][2] = {{std::cos(b.psi), std::sin(b.psi)}, {-std::sin(b.psi), std::cos(b.psi)}};
    const double d[2] = {b.x - a.x, b.y - a.y};
    auto radius = [](const Box& o, const double (&u)[2][2], const double* n) {
        return o.hl * std::fabs(u[0][0] * n[0] + u[0][1] * n[1]) + o.hw * std::fabs(u[1][0] * n[0] + u[1][1] * n[1]);
    };
    for (const auto* axes : {&ax, &bx})
        for (int i = 0; i < 2; ++i) {
            const double* n = (*axes)[i];
            if (std::fabs(d[0] * n[0] + d[1] * n[1]) > radius(a, ax, n) + radius(b, bx, n)) return false;
        }
    return true;
}

}  // namespace

void cross(const Constraints& cs, const Percept& p, const Scene& sc, const std::string& last_label,
           const Problem& base, Constraints::Result& out, bool hard_before) {
    constexpr double DT = 0.1, T_CHECK = 10.0, HALF_STEP = 0.125;  // tracks are sampled every 0.25 s
    // the boxes grown as PDM-Lite grows them: its own x1.3 in length and x1.2 in width when going over 5 m/s now (not
    // from rest), others' x1.2-1.5 in length at speed (their_*: each end, each side) [m]
    constexpr double THEIR_END = 0.5, THEIR_SIDE = 0.2;
    constexpr double GIVE = 1.0;  // the plan may be this far off the judged drive at a crossing moment [m]
    const ConstraintOptions& opt = cs.opt;
    const NmpcOptions& no = cs.nmpc_opt;
    if (p.route == nullptr) return;
    const double OWN_END = p.v0 > 5.0 ? 0.75 : 0.0, OWN_SIDE = p.v0 > 5.0 ? 0.2 : 0.0;
    const double length = p.front0 - p.rear0;
    const bool going = last_label.rfind("cross", 0) == 0;
    const int last_id = last_label.rfind("cross:", 0) == 0 ? std::atoi(last_label.c_str() + 6) : 0;

    // Each crosser at the moments it is near the ego's path (its body within the ego's width and cross_side of the
    // path, as an envelope in path coordinates): when, its box then, and the stretch of the path its envelope takes
    // up. The ego is judged against its box at the same moment, as PDM-Lite does: the envelope alone, where the path
    // slants across the oncoming lane (route 10's left turn), took up 5-16 m for 1-2 s, and every gap read as shut.
    struct Spot { double t, lo, hi, s; Box box, plain; };  // plain: its body and the fixed margin, not grown with t
    struct Way { const Crosser* x; std::vector<Spot> spots; bool vulnerable = false; };  // a bike or a pedestrian
    std::vector<Way> ways;
    const double reach = 0.5 * cs.body.width + opt.cross_side;
    for (const Crosser& x : p.crossers) {
        const Track* tr = nullptr;
        for (const Track& t : p.tracks)
            if (t.actor->id == x.id) tr = &t;
        if (tr == nullptr) continue;
        const Actor& a = *tr->actor;
        Way w{&x, {}, a.kind == Actor::walker || a.kind == Actor::bike};
        const double until = w.vulnerable ? opt.cross_walker_horizon
                             : tr->speed < opt.cross_slow_speed ? opt.cross_slow_horizon : INF;
        // PDM-Lite's growth of a moving car's box with how far ahead it is forecast (autopilot.py
        // predict_other_actors_bounding_boxes: length x max(1.2, 1.5 t/2 s), width x max(1.0, 1.3 t/2 s) above 1 m/s).
        // The fixed THEIR_END/THEIR_SIDE alone were under PDM-Lite's from 0.8 s on, and with cross_buffer 0 a gap
        // judged on them left no room for the plan trailing its drive (pdmgap: route 10 at 60 %, struck by a car 1.3 s
        // out it was judged to clear; route 103 the same).
        const bool moving = tr->speed >= 1.0;
        for (size_t i = 0; i < tr->t.size() && i < a.t.size(); ++i)
            if (tr->t[i] <= until && std::fabs(tr->e[i]) - tr->ext_e[i] < reach && tr->s[i] + tr->ext_s[i] + opt.gate_margin > p.rear0) {
                const double fx = moving ? std::max(1.2, 1.5 * tr->t[i] / 2.0) : 1.0;
                const double fy = moving ? std::max(1.0, 1.3 * tr->t[i] / 2.0) : 1.0;
                const double hl = std::max(0.5 * a.length + THEIR_END, fx * 0.5 * a.length);
                const double hw = std::max(0.5 * a.width + THEIR_SIDE, fy * 0.5 * a.width);
                w.spots.push_back({tr->t[i], tr->s[i] - tr->ext_s[i] - opt.gate_margin, tr->s[i] + tr->ext_s[i] + opt.gate_margin,
                                   tr->s[i], Box{a.x[i], a.y[i], hl, hw, a.psi[i]},
                                   Box{a.x[i], a.y[i], 0.5 * a.length + THEIR_END, 0.5 * a.width + THEIR_SIDE, a.psi[i]}});
            }
        if (!w.spots.empty()) ways.push_back(std::move(w));
    }
    if (ways.empty()) return;
    double s_gate = INF;  // held, the front stays behind the nearest any of them comes
    for (const Way& w : ways)
        for (const Spot& sp : w.spots) s_gate = std::min(s_gate, sp.lo);
    s_gate = std::max(s_gate, p.front0);
    // The limit (in the agent PDM-Lite's target where CARLA's sign is lower: simlingo_nmpc_agent.py), turning in a
    // junction at most cross_speed_max (PDM-Lite's max_speed_in_junction). (Held to 0.72 of the limit, a car at 10
    // m/s crossing straight ahead of another slowed and came to the crossing as it did: crossing_yield.)
    bool turning = false;
    for (size_t i = 0; i < p.bend_s.size(); ++i)
        turning = turning || (std::fabs(p.bend_kappa[i]) > 0.05 && p.section(p.bend_s[i]).junction);
    const double v_top = turning ? std::max(std::min(sc.v_max, opt.cross_speed_max), std::min(p.v0, sc.v_max)) : sc.v_max;
    double s_hold = p.front0;  // where the front waits for its gap (set below: the furthest clear point)

    // The ego from now, its speed capped at v_c until t_hold (and not past the gate before then), then as hard as it
    // can within the bends' speed; its front every DT, rolling up to the gate so as to be moving as it opens. Launched
    // as PDM-Lite launches the same car on full throttle (route 10: 0.05 to 5.0 m/s in 0.95 s, under way in 0.15 s,
    // 4-7 m/s^2): from rest 0.2 s late, at 0.95 of what the car can. With merge.cpp's 0.5 s and 0.85 the car was 5.6 m
    // on at 2 s where PDM-Lite is 11, and none of the stream's gaps (free 1.0-1.9 s at the line) fitted.
    auto bend_cap = [&](double s) {
        double v = v_top;
        for (size_t i = 0; i < p.bend_s.size(); ++i)
            if (p.bend_s[i] >= s - 1.0) {
                // a bend in a junction at what grip allows (turn.hpp), elsewhere at merge_a_lat
                const double a_lat = p.section(p.bend_s[i]).junction ? no.junction_mu * cs.params.g : opt.merge_a_lat;
                const double vb = bend_speed(v_top, p.bend_kappa[i], a_lat);
                v = std::min(v, std::sqrt(vb * vb + 2.0 * no.a_ref * std::max(0.0, p.bend_s[i] - s)));
            }
        return v;
    };
    auto run = [&](double t_hold, double v_c) {
        std::vector<double> front{p.front0};
        double v = p.v0, f = p.front0;
        // the launch's 0.2 s from a standstill only (pdmturn2_r10, 10.9 s: rolling at 0.47 m/s and 1.6 m/s^2, the drive
        // judged it standing 0.2 s more, the plan was held there by the gates below and braked the start away)
        const double launch = p.v0 < 0.1 && p.z0[IA] < 0.5 ? 0.2 : 0.0;
        for (double t = 0.0; t < T_CHECK; t += DT) {
            double cap = bend_cap(f - 0.5 * length);
            if (t < t_hold) cap = std::min(cap, v_c);
            if (t < launch) cap = 0.0;
            const double a = 0.95 * cs.params.a_drive(v);
            v = std::max(0.0, std::min(v + a * DT, std::max(cap, v - 1.5 * no.a_ref * DT)));
            if (t < t_hold && f + v * DT > s_hold) v = std::max(0.0, (s_hold - f) / DT);
            f += v * DT;
            front.push_back(f);
        }
        return front;
    };
    auto front_at = [&](const std::vector<double>& front, double t) {
        const double i = std::clamp(t / DT, 0.0, static_cast<double>(front.size() - 1));
        const size_t k = static_cast<size_t>(i);
        return k + 1 < front.size() ? front[k] + (i - k) * (front[k + 1] - front[k]) : front.back();
    };
    auto drive_from = [&](double t_hold) {  // rolling as the gate opens, if it can be
        if (t_hold <= 0.0) return run(0.0, v_top);
        double lo = 0.0, hi = v_top;
        for (int i = 0; i < 12; ++i) {
            const double mid = 0.5 * (lo + hi);
            (front_at(run(t_hold, mid), t_hold) <= s_hold + 1e-6 ? lo : hi) = mid;
        }
        return run(t_hold, lo);
    };
    auto own_box = [&](double front) {  // on the path, where its front is
        const Pose q = p.route->pose(front - 0.5 * length);
        return Box{q.x, q.y, 0.5 * length + OWN_END, 0.5 * cs.body.width + OWN_SIDE, q.psi};
    };
    // Where it waits: the furthest front, on from where it is, at which its body stays cross_wait_margin clear of
    // every crosser's box at every moment predicted (rolled up to the path's envelope only, s_gate, its box met
    // the cars passing there: noback_r10, the front 10.5 m on, every hold failed). Searched to 8 m past s_gate.
    {
        constexpr double STEP = 0.25;
        const double m = opt.cross_wait_margin;
        auto clear_at = [&](double f) {
            Box b = own_box(f);
            b.hl += m, b.hw += m;
            for (const Way& w : ways)
                for (const Spot& sp : w.spots)
                    // against their plain boxes: grown with forecast time (x6 in length 8 s out) they pushed the
                    // wait point 7 m short of a stop sign's line, where the stop never counted (Bench2Drive wants the
                    // car at rest within 4 m of the sign), so the sign was never released and the car stood there
                    // for good (220 sweep: NonSignalizedJunctionLeftTurnEnterFlow 209, 214, 215; PDM-Lite waits at
                    // the line). The gap itself is still judged on the grown boxes.
                    if (overlap(b, sp.plain)) return false;
            return true;
        };
        double f = p.front0;  // where it stands, if even that is not clear (standing still is not judged)
        if (clear_at(f))
            while (f + STEP <= s_gate + 8.0 && clear_at(f + STEP)) f += STEP;
        s_hold = f;
    }
    // A gap the ego has started across is kept on half the buffer (a start called off leaves it standing in their path).
    auto buffer_of = [&](const Way& w) {
        return going && (last_id == 0 || last_id == w.x->id) ? 0.5 * opt.cross_buffer : opt.cross_buffer;
    };
    std::vector<std::string> why;
    // set off already on this gap: the window counted from then (at least CROSS_MIN_WINDOW on, for what is near)
    constexpr double CROSS_MIN_WINDOW = 0.5;
    static const bool CROSS_FRESH = std::getenv("CROSS_SETOFF_WINDOW") == nullptr;  // the old window, to compare
    const bool set_off = going && cs.cross_go_t >= 0.0;
    double window = opt.cross_forecast;
    auto judge = [&](const std::vector<double>& front, double t_go) {
        for (const Way& w : ways) {
            const double b = buffer_of(w);
            // A bike or a pedestrian on the path is never gone ahead of, however far off its moments are: the drive's
            // front short of where it takes up the path at each of them, so the car stops behind and waits until it is
            // across (VehicleTurningRoute 0/5 in the 220 sweep: route 17's cyclist rode out from the kerb 8-12 m ahead,
            // the car judged it could go ahead of it, committed, and hit it; 48, 89, 90 the same)
            if (w.vulnerable)
                for (const Spot& sp : w.spots)
                    if (front_at(front, sp.t) > std::max(sp.lo, p.front0 + 0.2)) {
                        char buf[96];
                        std::snprintf(buf, sizeof buf, "%d (bike/pedestrian) at %.2f s: waiting until it is across", w.x->id, sp.t);
                        why.push_back(buf);
                        if (why.size() > 2) why.erase(why.begin());
                        return false;
                    }
            for (const Spot& sp : w.spots) {
                // further off than cross_forecast from when it goes: judged again as it comes (PDM-Lite's 2 s, from
                // now as it decides to go now; from the hold, or a hold of 1.4 s passed with a car due at 2.7 s)
                if (sp.t > std::max(0.0, t_go) + window) continue;
                for (double t = std::max(0.0, sp.t - b - HALF_STEP); t <= sp.t + b + HALF_STEP + 1e-9; t += 0.05)
                    // not where it stands now (waiting there is base's too: at the line, its grown box and those of
                    // the cars passing 2-3 m ahead touched, and no hold was ever clear)
                    if (front_at(front, t) > p.front0 + 0.2 && overlap(own_box(front_at(front, t)), sp.box)) {
                        char buf[160];
                        std::snprintf(buf, sizeof buf, "%d at %.2f s, %.1f m on, the ego's front %.1f m on at %.2f s",
                                      w.x->id, sp.t, sp.s - p.front0, front_at(front, t) - p.front0, t);
                        why.push_back(buf);
                        if (why.size() > 2) why.erase(why.begin());  // the last holds tried before the one taken
                        return false;
                    }
            }
        }
        return true;
    };

    // Past where it could stop short of their path, the ego goes on with the gap it chose. "Short of their path" is
    // the furthest point it may wait at, s_hold (its box clear of every crosser's at every moment predicted), when that
    // is beyond s_gate. Against s_gate alone, which is clamped to the front and which the wait point may be up to 8 m
    // past, a car crept up to its wait point read as committed from 2.15 m/s (v^2 / 2|a_min| > 0.5 m), and went at full
    // throttle into a gap that had shut (sweep 24 Nov: routes 10, 103 at 2.4-2.5 m/s; 18 at 4.3 m/s, a pedestrian).
    const double s_stop_ok = std::max(s_gate, s_hold);
    const double stop_at = p.front0 + p.v0 * p.v0 / (2.0 * std::fabs(no.a_min));
    // Never committed past a pedestrian or a bike: braking for one is always right (route 18 sped up into a
    // pedestrian, route 17 into a cyclist).
    bool walker = false;
    for (const Way& w : ways) walker = walker || w.vulnerable;
    // Committed only where even the car's hard stop (cross_hard_decel, after cross_hard_lag; no lag once it is braking
    // for one already: route 44, the stop begun clear by 0.3 m, the next plan 0.2 s on counted the lag again, read it
    // as committed and went back to full throttle) would not stop it short;
    // where only that stop makes it, it is asked for (hard_only, below). Against a_min alone (4.6), a firetruck seen
    // late at 17 m/s held the ego to a gap that had shut: committed at "stops 9.1 m on, clear to 8.6 m on" (route 43),
    // "6.1 / 4.5" (194), where a hard stop takes 7.4 and 5.5 m, and struck.
    const double stop_hard =
        p.front0 + p.v0 * (hard_before ? 0.0 : opt.cross_hard_lag) + p.v0 * p.v0 / (2.0 * std::max(opt.cross_hard_decel, std::fabs(no.a_min)));
    const bool in_already = !walker && stop_hard > s_stop_ok + 0.5;
    const bool hard_only = !in_already && stop_at > s_stop_ok + 0.5;
    // Waiting is still given up (base hopeless, below) on the old test, past s_gate: moving through a junction the
    // clear wait point runs on ahead, and with base kept the plan swapped cross/merge/base mid-turn and swung wide
    // (route 29 out of its lanes in 2 of 3 runs with in_already there, 0 of 2 without).
    const bool past_gate = !walker && stop_at > s_gate + 0.5;
    std::vector<double> holds{0.0};
    for (const Way& w : ways)
        for (double lag = -0.5; lag < 1.05; lag += 0.1) {
            const double h = w.spots.back().t + lag;
            if (h > 0.0) holds.push_back(h);
        }
    std::sort(holds.begin(), holds.end());
    double t_hold = -1.0;
    for (double h : holds) {
        // Every plan judges the next cross_forecast afresh, as PDM-Lite does each tick. (Counted from the set-off, at
        // least CROSS_MIN_WINDOW, as before 22 Nov, a car whose crossing was over 2 s off at the set-off was never
        // judged: route 103, pdmgap r103_turn1, 1.4 s after setting off the window was 0.6 s, the oncoming car due
        // across the turn at 1.25-2.5 s overlapped the judged drive at 1.75 s and was not looked at; it hit the ego.)
        window = CROSS_FRESH || !(set_off && h <= 0.0)
                     ? opt.cross_forecast
                     : std::max(CROSS_MIN_WINDOW, opt.cross_forecast - (sc.t - cs.cross_go_t));
        if (judge(drive_from(h), h)) {
            t_hold = h;
            break;
        }
    }
    // set off and past stopping short of their path: on, whatever later gap there is (commit_r10: going ahead of a
    // car 2.9 s off, launched slower than judged, at 25.35 s in the oncoming lane at 5 m/s the gap read shut, a hold of
    // 2.6 s was clear, it braked to rest in the lane and the car hit it)
    if (t_hold != 0.0 && going && in_already) {
        t_hold = 0.0;
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "cross: no stopping short of their path now, going on (stops %.1f m on, clear to %.1f m on)",
                      stop_hard - p.front0, s_stop_ok - p.front0);
        out.notes.push_back(buf);
    } else if (t_hold != 0.0 && hard_only) {
        // going now is not clear, and the plans' braking does not stop it short of their path: a hard stop does
        out.emergency_stop = cs.hard_stop = true;
        char buf[160];
        std::snprintf(buf, sizeof buf, "cross: gap shut, hard stop (stops %.1f m on at the limit, %.1f m hard, clear to %.1f m on)",
                      stop_at - p.front0, stop_hard - p.front0, s_stop_ok - p.front0);
        out.notes.push_back(buf);
    }
    // going now: when it set off (kept while it goes on), else not going
    if (t_hold == 0.0) {
        if (!going || cs.cross_go_t < 0.0) cs.cross_go_t = sc.t;
    } else {
        cs.cross_go_t = -1.0;
    }
    if (t_hold < 0.0) {
        std::string note = "cross: no gap clear";
        for (const std::string& w : why) note += "; " + w;
        out.notes.push_back(note);
        return;
    }
    const std::vector<double> front = drive_from(t_hold);
    if (std::getenv("CROSS_DEBUG") != nullptr)  // each crosser's moments on the path against the judged drive
        for (const Way& w : ways) {
            std::string d = "cross dbg " + std::to_string(w.x->id) + ":";
            for (const Spot& sp : w.spots) {
                char b[96];
                std::snprintf(b, sizeof b, " t%.2f s%.1f[%.1f,%.1f] f%.1f", sp.t, sp.s - p.front0, sp.lo - p.front0,
                              sp.hi - p.front0, front_at(front, sp.t) - p.front0);
                d += b;
            }
            out.notes.push_back(d);
        }
    // which it goes ahead of: its centre past theirs when they are on the path
    int first_ahead = 0;
    double t_first = INF;
    for (const Way& w : ways)
        if (front_at(front, w.spots.front().t) - 0.5 * length > w.spots.front().s && w.spots.front().t < t_first)
            t_first = w.spots.front().t, first_ahead = w.x->id;

    // never across ahead of an emergency vehicle, which does not give way (route 14), unless committed already
    if (!in_already)
        for (const Way& w : ways)
            if (front_at(front, w.spots.front().t) - 0.5 * length > w.spots.front().s)
                for (const Track& t : p.tracks)
                    if (t.actor->id == w.x->id && t.actor->emergency) {
                        out.notes.push_back("cross: not across ahead of an emergency vehicle");
                        return;
                    }
    Candidate c;
    c.label = first_ahead != 0 ? "cross:" + std::to_string(first_ahead) : "cross";
    c.problem = base;
    Problem& pr = c.problem;
    pr.v_max = v_top;
    pr.a_lat_ref = opt.merge_a_lat;
    pr.a_max = INF;  // full throttle, as PDM-Lite goes
    pr.w_accel = 0.02, pr.w_lat = 0.05;  // and not held back by the cost (route 10: it trailed the drive judged on)
    pr.seed_v_ref = true;  // and solved from that drive, not from the last plan
    // the speed asked for is the drive the gap was judged on (not SimLingo's, which waits)
    pr.v_ref_t.clear(), pr.v_ref.clear();
    for (size_t i = 0; i + 1 < front.size(); ++i) {
        pr.v_ref_t.push_back((i + 0.5) * DT);
        pr.v_ref.push_back(std::max(i * DT < t_hold ? 0.0 : 0.5 * v_top, (front[i + 1] - front[i]) / DT));
    }
    // at each moment one is on the path, the plan within GIVE of the judged drive: its front no further on where the
    // drive is behind the crosser (rolled through as it moves on), its rear no less far where the drive is past it
    for (const Way& w : ways) {
        const double b = buffer_of(w) + HALF_STEP;
        for (const Spot& sp : w.spots) {
            const bool past = front_at(front, sp.t) - 0.5 * length > sp.s;
            // no give where the drive stands: each plan's give, taken, moved the next plan's standing point on, and
            // the car crept into the stream's lane at 0.5-1 m/s (cross2_r10, 15-22 s: a car's centre 0.5 m behind
            // the ego's front)
            const double ahead_at = front_at(front, sp.t + b);
            // (moving, the give all the same: the plan cannot stop where the drive stands)
            const double give = ahead_at > p.front0 + 0.2 || p.v0 > 0.3 ? GIVE : 0.0;
            Gate g{past ? front_at(front, std::max(0.0, sp.t - b)) - length - GIVE : ahead_at + give,
                   std::max(0.0, sp.t - b), sp.t + b, !past};
            g.taper = false;
            pr.gates.push_back(g);
        }
    }
    stay_behind(pr, p);
    // Not held for a merger it is through ahead of: on the judged drive its rear MERGE_CLEAR_M + MERGE_CLEAR_S of the
    // merger's speed past where the merger's rear comes in, by then (launch_r10, 10.15 s: going across, a cross-road
    // car at its stop sign due in the lane at 7.1-7.9 s put a gate 10.65 m on till then; the plan, at 1.4 m/s off
    // full throttle, could not stop short of it, and the ego braked to rest from its start, twice)
    constexpr double MERGE_CLEAR_M = 6.0, MERGE_CLEAR_S = 1.0;  // [m], [s]
    wait_for_mergers(pr, p, opt, [&](const Merger& m) {
        return front_at(front, m.t_in) - length > m.s_in + MERGE_CLEAR_M + MERGE_CLEAR_S * m.speed;
    });
    char buf[120];
    std::snprintf(buf, sizeof buf, "cross: clear, from %.1f s, ahead of %d", t_hold, first_ahead);
    std::string note = buf;
    for (const std::string& w : why) note += "; sooner: " + w;
    out.notes.push_back(note);
    if (static_cast<int>(out.candidates.size()) >= opt.pool) return;
    out.cross = c.label;
    out.candidates.push_back(std::move(c));
    // waiting is over once the ego is on its way across and cannot stop short
    if (going && past_gate) out.candidates.front().hopeless = true;
}

std::vector<double> pass_profile(const std::vector<Gate>& gates, const std::vector<Chaser>& chasers,
                                 const std::vector<double>& times, double chaser_margin) {
    const int N = static_cast<int>(times.size()) - 1;
    std::vector<double> floor(N, -INF);
    for (int k = 0; k < N; ++k) {
        const double t = times[k + 1];
        for (const Gate& gt : gates)
            if (!gt.before && gt.t_from <= t && t <= gt.t_to) floor[k] = std::max(floor[k], gt.s);
        for (const Chaser& c : chasers)
            if (t >= c.t_from) floor[k] = std::max(floor[k], sample(c.t, c.s_front, t) + chaser_margin);
    }
    return floor;
}

std::vector<SX> pass_rows(const Stage& g) {  // the rear past the passing gates
    const UrbanNMPC& n = *g.nmpc;
    const SX rear = g.x(IS) - 0.5 * n.body.length - n.body.cg_to_center;
    return {g.floor_on * (g.floor_s - rear) + (g.floor_on - 1.0)};
}

}  // namespace ex
