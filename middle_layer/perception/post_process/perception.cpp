#include "perception/perception.hpp"

#include <cmath>

#include "perception/classify.hpp"
#include "perception/tracks.hpp"

namespace ex {

Percept Perception::perceive(const Scene& sc, const Path& route, const Eigen::Matrix<double, NX, 1>& z0) const {
    Percept p;
    p.route = &route;
    p.z0 = z0;
    const double s0 = p.s0 = z0[IS];
    p.v0 = sc.ego.v;
    p.front0 = s0 + 0.5 * body.length - body.cg_to_center;
    p.rear0 = s0 - 0.5 * body.length - body.cg_to_center;
    p.lanes = sc.lanes;
    if (p.lanes.empty()) p.lanes.push_back(LaneSection());

    // the actors in path coordinates, projected onto the stretch of route around the car, those near it kept
    const Projector project(route, s0 - 50.0, s0 + opt.look_ahead + 80.0);
    for (const Actor& a : sc.actors) {
        Track tr;
        if (make_track(a, project, tr) && near_route(tr, s0, p.rear0, opt.look_ahead)) p.tracks.push_back(std::move(tr));
    }
    // A car parked on its own may open its door into the lane (Bench2Drive VehicleOpensDoorTwoWays, routes 74-76: one
    // car, no other parked within 99 m): it gets a door to keep clear of (classify). Not a car in a row (parking-lot
    // and kerbside rows 5.5 m apart, routes 7, 73, 77, 124, 125): a door on each of them narrowed the lane, and the
    // car stood for good behind a queue it could have closed up on (route 7).
    if (opt.door_reach > 0.0)
        for (Track& tr : p.tracks) {
            const Actor& a = *tr.actor;
            if (a.kind != Actor::vehicle || !a.parked || a.length <= 3.0) continue;
            bool alone = true;
            for (const Actor& b : sc.actors)
                if (&b != &a && b.kind == Actor::vehicle && b.parked && !b.t.empty() &&
                    std::hypot(b.x[0] - a.x[0], b.y[0] - a.y[0]) < opt.door_alone) alone = false;
            tr.door = alone;
        }
    for (double s = s0; s <= std::min(route.length(), s0 + opt.look_ahead); s += 2.0)
        p.bend_s.push_back(s), p.bend_kappa.push_back(route.curvature(s));
    classify(p, body, opt, project);
    return p;
}

}  // namespace ex
