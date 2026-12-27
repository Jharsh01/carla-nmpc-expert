#include "nmpc/constraint/movers.hpp"

#include <algorithm>
#include <cmath>

#include "nmpc/stage.hpp"

namespace ex {

constexpr double MOVER_REST_V = 0.3;  // [m/s] at rest, for the clearance kept to still things as it is now
constexpr double MOVER_REST_GIVE = 0.1, MOVER_REST_INSIDE = 1.5;  // [m]

using casadi::sq;

std::vector<MoverSlot> nearest_movers(const std::vector<Mover>& movers, const std::vector<double>& times,
                                      const std::vector<double>& s_plan, const std::vector<double>& e_plan,
                                      const Body& body, const NmpcOptions& opt, const double* z0) {
    const int N = static_cast<int>(times.size()) - 1;
    const double r_ego = std::hypot(body.length / 6.0, 0.5 * body.width);
    std::vector<MoverSlot> slots;
    for (const Mover& mv : movers) {
        MoverSlot slot{INF, std::vector<double>(N), std::vector<double>(N), std::vector<double>(N)};
        double margin = std::isnan(mv.margin) ? opt.margin : mv.margin;
        // At rest already within a still thing's margin (a parked car, an object): kept no nearer than it is now, not
        // `margin` off. Route 49 (25 Dec): set off 0.76 m beside a row of parked cars in a 3 m lane, 0.01 m inside
        // their clearance circles; every plan that moved went a little further in before it could edge away, and the
        // car stood the route's 72 s at its start. (At rest only: a margin closed while driving stays a margin.)
        if (z0 != nullptr && std::fabs(z0[IV]) < MOVER_REST_V && mv.held_at_rest && !mv.t.empty()) {
            double gap = INF;
            for (int i = 0; i < 3; ++i) {
                const double d = -body.cg_to_center + (i - 1) * body.length / 3.0;
                gap = std::min(gap, std::hypot(z0[IS] + d * std::cos(z0[IPSI]) - mv.s[0], z0[IE] + d * std::sin(z0[IPSI]) - mv.e_y[0]) - r_ego - mv.radius);
            }
            // already inside its circles (route 7, 25 Dec: pulling out of a parking bay, the car parked across beside
            // its rear): no nearer than now less MOVER_REST_GIVE, as the rear swings out a little on the way off
            if (gap < margin) margin = std::max(-MOVER_REST_INSIDE, std::min(gap, gap < 0.0 ? gap - MOVER_REST_GIVE : gap));
        }
        for (int k = 0; k < N; ++k) {
            const double t = times[k + 1];
            slot.s[k] = sample(mv.t, mv.s, t);
            slot.e[k] = sample(mv.t, mv.e_y, t);
            slot.R[k] = r_ego + mv.radius + mv.growth * t + margin;
            slot.distance = std::min(slot.distance, std::hypot(slot.s[k] - s_plan[k + 1], slot.e[k] - e_plan[k + 1]) - slot.R[k]);
        }
        slots.push_back(std::move(slot));
    }
    std::stable_sort(slots.begin(), slots.end(), [](const MoverSlot& a, const MoverSlot& b) { return a.distance < b.distance; });
    if (static_cast<int>(slots.size()) > opt.n_movers) slots.resize(opt.n_movers);
    return slots;
}

std::vector<SX> mover_rows(const Stage& g) {  // each of the body's three circles outside each mover's clearance circle
    const Body& b = g.nmpc->body;
    const SX c = cos(g.x(IPSI)), sn = sin(g.x(IPSI));
    std::array<SX, 3> sc, ec;  // the circles' centres, once for all movers
    for (int i = 0; i < 3; ++i) {
        const double d = -b.cg_to_center + (i - 1) * b.length / 3.0;
        sc[i] = g.x(IS) + d * c, ec[i] = g.x(IE) + d * sn;
    }
    std::vector<SX> out;
    for (const auto& [s, e, R, on] : g.movers)
        for (int i = 0; i < 3; ++i) out.push_back(on * (1.0 - (sq(sc[i] - s) + sq(ec[i] - e)) / sq(R)) + (on - 1.0));
    return out;
}

}  // namespace ex
