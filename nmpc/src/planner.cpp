#include "nmpc/planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace ex {

struct Planner::Impl {
    Perception perception;
    Constraints constraints;
    std::vector<std::unique_ptr<UrbanNMPC>> pool;
    std::vector<std::string> slot_label;
    std::string last_label;
    bool keep_lane = false;
    double hold_lane_until = -1.0;  // [s] keep_lane, the lane change called off until then (slack_contact)
    double round_until = -1.0;  // [s] just back from a way round: no lane change called off until then
    double back_since = -1.0;  // [s] since when the plans, at rest in contact, back up first
};

Planner::Planner(Path route_, VehicleParams params, Body body_, UrbanNMPC::Options nmpc_options, Options o)
    : route(std::move(route_)), body(body_), opt(o),
      impl_(std::make_unique<Impl>(Impl{Perception(body_, o), Constraints(body_, params, nmpc_options, o), {}, {}, {}})) {
    for (int i = 0; i < o.pool; ++i) {
        impl_->pool.push_back(std::make_unique<UrbanNMPC>(route, params, body, nmpc_options));
        impl_->slot_label.emplace_back();
    }
}

bool PathIntent::update(const std::vector<double>& s, const std::vector<double>& e) {
    double largest = -1.0;
    int largest_side = 0;
    for (size_t i = 0; i < s.size() && i < e.size(); ++i)
        if (s[i] >= from && std::abs(e[i]) > largest) largest = std::abs(e[i]), largest_side = e[i] > 0.0 ? 1 : -1;
    if (largest < 0.0) return manoeuvre;  // too short to tell
    offset = largest;
    side = largest_side;
    if (offset > enter) manoeuvre = true;
    else if (offset < exit) manoeuvre = false;
    return manoeuvre;
}

Planner::~Planner() = default;

void Planner::reset() {
    Impl& m = *impl_;
    for (auto& n : m.pool) n->reset();
    std::fill(m.slot_label.begin(), m.slot_label.end(), "");
    m.last_label.clear();
    m.keep_lane = false;
    m.hold_lane_until = -1.0;
    m.round_until = -1.0;
    m.back_since = -1.0;
    m.constraints.reset();
}

void Planner::set_route(Path next, Pose old_frame) {
    for (auto& n : impl_->pool) n->set_route(next, old_frame);
    route = std::move(next);
}

Decision Planner::step(const Scene& sc) {
    Impl& m = *impl_;
    const auto start = std::chrono::steady_clock::now();
    Decision out;
    const UrbanNMPC& nmpc = *m.pool[0];

    // ---- perceive the scene (the middle layer), and build the candidates from it

    Percept p = m.perception.perceive(sc, route, m.pool[0]->path_state(sc.ego));
    if (m.constraints.opt.ignore_mergers) {  // the stream is not yielded to (ConstraintOptions::ignore_mergers)
        if (!p.mergers.empty()) p.notes.push_back("mergers ignored");
        p.mergers.clear(), p.joining.clear();
    }
    Constraints::Result built = m.constraints.build(p, sc, m.last_label);
    out.notes = p.notes;
    out.notes.insert(out.notes.end(), built.notes.begin(), built.notes.end());
    std::vector<Candidate>& cands = built.candidates;
    const bool committed = built.committed;
    const double s0 = p.s0;
    auto section = [&](double s) -> const LaneSection& { return p.section(s); };

    // ---- solve them in parallel, each candidate on the NMPC that solved it last time if there is one

    std::vector<int> slot_of(cands.size(), -1);
    std::vector<bool> taken(m.pool.size(), false);
    for (size_t i = 0; i < cands.size(); ++i)
        for (size_t j = 0; j < m.pool.size(); ++j)
            if (!taken[j] && m.slot_label[j] == cands[i].label) slot_of[i] = static_cast<int>(j), taken[j] = true;
    for (size_t i = 0; i < cands.size(); ++i)
        if (slot_of[i] < 0)
            for (size_t j = 0; j < m.pool.size(); ++j)
                if (!taken[j]) {
                    slot_of[i] = static_cast<int>(j), taken[j] = true;
                    m.slot_label[j] = cands[i].label;
                    m.pool[j]->reset();
                    break;
                }
    std::vector<std::thread> threads;
    auto solve = [&](size_t i) {
        Candidate& c = cands[i];
        if (!c.hopeless) {
            c.plan = m.pool[slot_of[i]]->solve(c.problem);
            return;
        }
        c.plan.status = "not solved: hopeless";  // a plan's shape, for the log; never chosen
        c.plan.times.assign(nmpc.N + 1, 0.0);
        c.plan.x = Eigen::MatrixXd::Zero(nmpc.N + 1, NX);
        c.plan.u = Eigen::MatrixXd::Zero(nmpc.N, NU);
        c.plan.slack_max.assign(UrbanNMPC::groups().size(), 1e9);
        m.pool[slot_of[i]]->reset();
    };
    for (size_t i = 1; i < cands.size(); ++i) threads.emplace_back([&, i] { solve(i); });
    solve(0);
    for (auto& th : threads) th.join();

    // ---- choose: the cheapest of those within their constraints, the last choice favoured

    const UrbanNMPC::Options& no = nmpc.opt;
    auto score = [&](const Candidate& c) {
        const Plan& pl = c.plan;
        double J = 0.0;
        for (int k = 0; k < nmpc.N; ++k) {
            const double dt = (pl.times[k + 1] - pl.times[k]) / no.h, t = pl.times[k + 1];
            const double v = pl.x(k + 1, IV), a = pl.x(k + 1, IA), s = pl.x(k + 1, IS);
            const double v_des = std::min(sc.v_max, sc.v_ref.empty() ? sc.v_max : sample(sc.v_ref_t, sc.v_ref, t));
            const double a_lat = v * v * std::tan(pl.x(k + 1, IDELTA)) / nmpc.p.L();
            const LaneSection& l = section(s);
            J += dt * (no.w_speed * (v - v_des) * (v - v_des) + no.w_accel * a * a + no.w_lat * a_lat * a_lat +
                       opt.w_out_of_lane * std::pow(pl.x(k + 1, IE) - 0.5 * (l.lo + l.hi), 2));
        }
        for (size_t i = 0; i < pl.slack_max.size(); ++i)
            J += (i + 1 == pl.slack_max.size() ? no.w_headway : no.w_slack) * pl.slack_max[i];
        if (c.label.rfind("pass:", 0) == 0) J += opt.pass_penalty;
        return J;
    };
    int best = -1, best_rank = -1;
    for (size_t i = 0; i < cands.size(); ++i) {
        Candidate& c = cands[i];
        if (c.hopeless) continue;
        // within the hard constraints (the headway, the last group, is spacing, not contact)
        const double slack = *std::max_element(c.plan.slack_max.begin(), c.plan.slack_max.end() - 1);
        const bool ok = slack <= opt.slack_ok;
        c.score = score(c) * (c.label == m.last_label ? opt.hysteresis : 1.0);
        const int rank = (c.plan.success ? 2 : 0) + (ok ? 1 : 0);  // solved first: a failed plan is not to be driven
        if (rank > best_rank || (rank == best_rank && c.score < cands[best].score)) best = static_cast<int>(i), best_rank = rank;
    }
    // A clear way round a blocker is taken over waiting behind it, and kept once out in the other lane: the scores
    // weigh speeds against different references (base keeps SimLingo's, which stops while it waits), so on route 4
    // the choice flipped every plan or two and the car stopped half across.
    const auto progress = [&](const Plan& pl) { return pl.x(nmpc.N, IS) - s0; };
    for (size_t i = 0; i < cands.size(); ++i) {
        const Candidate& c = cands[i];
        if (c.label.rfind("borrow_", 0) != 0 || !c.plan.success || static_cast<int>(i) == best) continue;
        const double slack = *std::max_element(c.plan.slack_max.begin(), c.plan.slack_max.end() - 1);
        // the way round already driven is kept with a little slack (slack_wait): pulling out from rest close behind
        // the blocker its plan touched the corridor's edge by 0.1-0.5 m for a plan or two, the way round was given
        // up and taken again every 0.2 s, and the car never left (routes 35, 172, 176, 29 Nov)
        if (slack > (c.label == m.last_label ? opt.slack_wait : opt.slack_ok)) continue;
        const bool kept = committed && c.label == m.last_label;  // out in that lane, going on
        if (kept || progress(c.plan) > progress(cands[best].plan) + opt.pass_progress) {
            best = static_cast<int>(i);
            out.notes.push_back(kept ? "borrow: out in the other lane, going on" : "borrow: clear, going round");
        }
    }
    // SimLingo asks to go round and the way is clear (Constraints::build): gone round now, not once the plan gets
    // pass_progress further than waiting does, which on the way up to the blocker it may not
    for (size_t i = 0; i < cands.size() && !built.go.empty(); ++i) {
        const Candidate& c = cands[i];
        if (c.label != built.go || !c.plan.success || static_cast<int>(i) == best) continue;
        if (*std::max_element(c.plan.slack_max.begin(), c.plan.slack_max.end() - 1) > opt.slack_ok) continue;
        best = static_cast<int>(i);
        out.notes.push_back("borrow: SimLingo asks and it is clear, going round now");
    }
    // into a stream, judged clear (constraint/merge): gone into now. Waiting scores no worse while the plan is still
    // on its way to the entry, and the gap is gone a second later.
    for (size_t i = 0; i < cands.size() && !built.merge.empty(); ++i) {
        const Candidate& c = cands[i];
        if (c.label != built.merge || !c.plan.success || static_cast<int>(i) == best) continue;
        if (*std::max_element(c.plan.slack_max.begin(), c.plan.slack_max.end() - 1) > opt.slack_ok && !cands[0].hopeless) continue;
        best = static_cast<int>(i);
        out.notes.push_back("merge: going in");
    }
    // across a stream, judged clear (constraint/crossing: cross): gone across now, as for a merge
    for (size_t i = 0; i < cands.size() && !built.cross.empty(); ++i) {
        const Candidate& c = cands[i];
        if (c.label != built.cross || !c.plan.success || static_cast<int>(i) == best) continue;
        if (*std::max_element(c.plan.slack_max.begin(), c.plan.slack_max.end() - 1) > opt.slack_ok && !cands[0].hopeless) continue;
        best = static_cast<int>(i);
        out.notes.push_back("cross: going across");
    }
    // Running into something, with waiting given up: waiting weighed after all (PlannerOptions::slack_contact). The
    // contact groups: the corridor (the lane's edges and what stands in it) and the movers. Not "ahead": a merge rolls
    // through gates as they open and reads up to 15-28 m there on merges that go well (urban_scenarios
    // merge_from_rest_*), nor "behind" (chasers: theirs to slow for), grip or the headway.
    // Waiting is driven only when it is clean: it runs into nothing and stops short of the gates ahead (slack_wait).
    // Where it runs into the same car (a car alongside or coming up behind: routes 1, 69, 0.3-0.9 m either way) or
    // cannot stop before the merge's entry (route 120: 4-7 m past it), braking only leaves the car in that car's way,
    // half way into the merge.
    const auto contact = [&](const Candidate& c) { return std::max(c.plan.slack_max[0], c.plan.slack_max[1]); };
    const auto clean = [&](const Candidate& c) { return c.plan.success && std::max(contact(c), c.plan.slack_max[2]) <= opt.slack_wait; };
    if (best > 0 && cands[0].hopeless && contact(cands[best]) > opt.slack_contact) {
        Candidate& b = cands[0];
        b.hopeless = false;
        b.plan = m.pool[slot_of[0]]->solve(b.problem);
        b.score = score(b);
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s runs %.1f m into something, waiting runs %.1f m: %s", cands[best].label.c_str(),
                      contact(cands[best]), contact(b), clean(b) ? "waiting" : "going on");
        out.notes.push_back(buf);
        if (clean(b)) best = 0;
    }
    out.label = cands[best].label;
    out.plan = cands[best].plan;
    const bool was_round = m.last_label.rfind("borrow_", 0) == 0;
    if (was_round && out.label != m.last_label) m.round_until = sc.t + 3.0;
    if (out.label != m.last_label && !m.last_label.empty()) out.notes.push_back("switched from " + m.last_label + " to " + out.label);
    m.last_label = out.label;
    out.reverse = built.reverse;
    out.reverse_delta = built.reverse_delta;
    // At rest in contact (the corridor or a mover), the plan chosen backs up (and then goes on): v >= -1 m/s is
    // its only bound, but the car does not back up on a plan, it brakes at rest, and the next plan is the same. Route
    // 7 (25 Dec): angled out of a parking space, 0.16 m into the circles of the car parked beside, every plan backed
    // 0.7 m at full lock and came forward; the car stood 30 s. Backed up here instead, as for peeking, once the plans
    // have asked it for BACK_HOLD (not while peeking: that is edging out on purpose; 3 s: at a red light or a junction a car
    // passing close ends the contact within 1 s, routes 98, 208), by what they back (BACK_AT_LEAST to BACK_MAX), never nearer than peek_rear_gap to anything.
    {
        constexpr double BACK_MIN = 0.2, BACK_AT_LEAST = 0.5, BACK_MAX = 1.5, BACK_HOLD = 3.0, BACK_LOOK = 1.5;  // [m] x3, [s] x2
        const Plan& pl = cands[best].plan;
        double back = 0.0;
        int k_back = 0;
        if (out.reverse <= 0.0 && !built.peeking && std::fabs(p.v0) < 0.1 && pl.success && contact(cands[best]) > opt.slack_ok)
            for (int k = 0; k <= nmpc.N && pl.times[k] - pl.times[0] <= BACK_LOOK; ++k)
                if (pl.x(k, IS) - s0 < back) back = pl.x(k, IS) - s0, k_back = k;
        if (back < -BACK_MIN) {
            if (m.back_since < 0.0) m.back_since = sc.t;
            const double half = 0.5 * body.width + 0.5;
            double room = INF;
            for (const Track& tr : p.tracks)
                for (size_t i = 0; i < tr.t.size(); ++i)
                    if (tr.s[0] < p.s0 && std::fabs(tr.e[i] - p.z0[IE]) < tr.ext_e[i] + half)
                        room = std::min(room, p.rear0 - (tr.s[i] + tr.ext_s[i]) - opt.peek_rear_gap);
            if (sc.t - m.back_since >= BACK_HOLD && room > BACK_AT_LEAST) {
                out.reverse = std::min({std::max(-back, BACK_AT_LEAST), room, BACK_MAX});  // the agent backs from 0.3
                out.reverse_delta = pl.x(k_back / 2, IDELTA);
                char buf[96];
                std::snprintf(buf, sizeof buf, "at rest in contact, the plan backs up %.1f m first: backing up", -back);
                out.notes.push_back(buf);
            }
        } else if (out.reverse <= 0.0) {
            m.back_since = -1.0;
        }
    }
    out.emergency_stop = built.emergency_stop;
    // SimLingo's line leaves the lane, and even staying back along it runs into something: a car alongside in the
    // lane it goes to (route 140: 1.0-1.4 m into the car beside it, 2 s, then hit). The lane change is called off for
    // a while: the lane's own path, then the merge is judged again. Not with blockers ahead: going round them is the
    // way-round candidates' (route 31: held, the blockers read as parked with room beside them, and the car stood).
    // Nor just back from a way round: the car may still be out in the other lane, and held to the lane it is in it
    // stood there (route 172, 29 Nov: the blocker left the band as SimLingo's line swung over, the way round ended,
    // the hold kept the car in the oncoming lane and the next car struck it).
    // Nor from rest: standing there is staying back, and pulling out of a parking space (ParkingExit, route 191, 29
    // Nov) the line out of the space grazed the cars either side from the first plan; held to the lane's own path,
    // 4 m over in the driving lane, the car cut across at the car in front and stood against it for good.
    if (sc.asks_change != 0 && out.label == "base" && !was_round && sc.t >= m.round_until && p.blockers.empty() &&
        sc.ego.v > opt.hold_lane_min_speed && contact(cands[0]) > opt.slack_contact) {
        if (m.hold_lane_until < sc.t) out.notes.push_back("lane change called off: staying back along SimLingo's line runs into something");
        m.hold_lane_until = sc.t + opt.hold_lane;
    }
    out.keep_lane = m.keep_lane = built.peeking || (m.keep_lane && out.label.rfind("borrow_", 0) == 0) || sc.t < m.hold_lane_until;
    out.candidates = std::move(cands);
    out.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    return out;
}

}  // namespace ex
