#include "nmpc/constraint/stop.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "nmpc/stage.hpp"

namespace ex {

using casadi::sq;

void StopRules::reset() {
    stopped_since_.clear();
    released_.clear();
    seen_.clear();
    late_.clear();
}

std::vector<Gate> StopRules::gates(const Percept& p, const Scene& sc, double a_ref, const ConstraintOptions& opt,
                                   std::vector<std::string>& notes) {
    std::vector<Gate> out;
    std::set<int> present;
    const double front0 = p.front0, v0 = p.v0;
    for (const StopLine& st : sc.stops) {
        present.insert(st.id);
        const double to_line = st.s - front0;
        const bool light = st.kind == StopLine::red_light || st.kind == StopLine::amber_light;
        const double to_last = light && std::isfinite(st.at) ? st.at - front0 : -INF;
        if (to_line > opt.look_ahead || std::max(to_line, to_last) < -2.0) continue;
        const double decel = v0 * v0 / (2.0 * std::max(0.1, to_line));
        switch (st.kind) {
            case StopLine::route_end: out.push_back({st.s, 0.0, INF, true, true}); break;
            // not a route end: kept by the merge plans, which drop those (merge.cpp); route 136 (25 Dec), as a route end
            // the stop short of the fork was dropped by the merge plan driven, and the car went on into the wrong branch
            case StopLine::fork: out.push_back({st.s, 0.0, INF, true, false}); break;
            case StopLine::stop_sign:
                if (released_.count(st.id)) break;
                // at rest where the stop counts: the car's centre near the trigger area's centre when the map
                // gives it, else the front within 4 m of the line
                if (v0 < 0.1 && (std::isfinite(st.at) ? std::fabs(0.5 * (p.front0 + p.rear0) - st.at) < opt.stop_sign_reach
                                                      : to_line < 4.0)) {
                    if (!stopped_since_.count(st.id)) stopped_since_[st.id] = sc.t;
                    if (sc.t - stopped_since_[st.id] >= opt.stop_hold) {
                        released_.insert(st.id);
                        notes.push_back("stop sign: held, going on");
                        break;
                    }
                }
                out.push_back({st.s});
                break;
            case StopLine::amber_light:
            case StopLine::red_light: {
                // decided once per light: through if stopping would take more than the limit (on amber, more
                // than comfortable braking), else stop
                // through if stopping would take more than the limit (on amber, more than comfortable braking) both at
                // the line and at the last place the light still counts (the tail over the junction's edge), else stop:
                // at the line, or at that last place if the line is too near (Bench2Drive's red-light scenario turns
                // the light red as the car pulls away on green: routes 97 and 98, the front 0.7 and 1.4 m short of the
                // junction's edge at 5 m/s, 17 and 6 m/s^2 to stop there, driven through)
                if (!seen_.count(st.id)) {
                    seen_.insert(st.id);
                    const double limit = st.kind == StopLine::amber_light ? a_ref * 1.5 : opt.dilemma_decel;
                    const double decel_last = to_last > 0.0 ? v0 * v0 / (2.0 * std::max(0.1, to_last)) : INF;
                    char buf[96];
                    // (a little harder there: TAIL keeps 0.6 m of margin, and route 59 went through needing 4.7)
                    if ((decel > limit || to_line < -0.5) && decel_last <= limit + 1.0) {
                        late_.insert(st.id);
                        std::snprintf(buf, sizeof buf, "light: %.1f m/s^2 to stop at its last place", decel_last);
                        notes.push_back(buf);
                    } else if (decel > limit || to_line < -0.5) {
                        released_.insert(st.id);
                        std::snprintf(buf, sizeof buf, "light: %.1f m/s^2 to stop, going through", decel);
                        notes.push_back(buf);
                    }
                }
                if (!released_.count(st.id)) out.push_back({late_.count(st.id) ? st.at : st.s});
                break;
            }
        }
    }
    for (auto* ids : {&seen_, &released_, &late_})
        for (auto it = ids->begin(); it != ids->end();) it = present.count(*it) ? std::next(it) : ids->erase(it);
    for (auto it = stopped_since_.begin(); it != stopped_since_.end();)
        it = present.count(it->first) ? std::next(it) : stopped_since_.erase(it);
    return out;
}

std::vector<double> stop_profile(const std::vector<Gate>& gates, const std::vector<double>& times, double front_now,
                                 bool tapered_only, double roll_through) {
    const int N = static_cast<int>(times.size()) - 1;
    std::vector<double> cap(N, INF);
    for (int k = 0; k < N; ++k) {
        const double t = times[k + 1];
        for (const Gate& gt : gates)
            if (gt.before && gt.t_from <= t && t <= gt.t_to && (gt.taper || !tapered_only))
                // at the last step, a gate rolled through as it opens (taper off) is moved on by `roll_through`: the room
                // to stop from the speed asked for then, which the last step's row adds to the front. Without it, while
                // the gate opens beyond the horizon (2 s) the plan must be able to stop at it, and comes up to it
                // crawling (route 8, pdmtune_r8 at 10 s: plans ending at 2.4 m/s where 6.4 was asked)
                cap[k] = std::min(cap[k], gt.s + (k == N - 1 && !gt.taper ? roll_through : 0.0));
        // never asked to go back: a stop line the front is already over holds the car where it is
        if (std::isfinite(cap[k])) cap[k] = std::max(cap[k], front_now);
    }
    return cap;
}

double stop_speed(double v, double cap, double front, const NmpcOptions& opt) {
    return std::isfinite(cap) ? std::min(v, std::sqrt(2.0 * opt.a_ref * std::max(0.0, cap - front))) : v;
}

std::vector<SX> stop_rows(const Stage& g) {  // the front behind the stop gates, at the last step with the distance to stop in
    const UrbanNMPC& n = *g.nmpc;
    const SX front = g.x(IS) + 0.5 * n.body.length - n.body.cg_to_center;
    const SX stop = g.terminal * sq(g.x(IV)) / (2.0 * n.opt.a_stop);
    return {g.cap_on * (front + stop - g.cap_s) + (g.cap_on - 1.0)};
}

}  // namespace ex
