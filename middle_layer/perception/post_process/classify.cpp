#include "perception/classify.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "perception/lanes.hpp"

namespace ex {

namespace {

std::string fmt(const char* format, double a, double b = 0.0, double c = 0.0) {
    char buf[160];
    std::snprintf(buf, sizeof buf, format, a, b, c);
    return buf;
}

}  // namespace

void classify(Percept& p, const Body& body, const PerceptionOptions& opt, const Projector& project) {
    const auto& z0 = p.z0;
    const double front0 = p.front0, rear0 = p.rear0;
    for (size_t k = 0; k < p.tracks.size(); ++k) {
        const Track& tr = p.tracks[k];
        const Actor& a = *tr.actor;
        const size_t n = tr.t.size();
        const bool aligned = tr.cos_rel > 0.5, opposed = tr.cos_rel < -0.5;
        // traffic coming the other way, to wait for before borrowing its lane; not a parked car facing the ego (Bench2Drive
        // routes 4 and 6: a row parked on the far side held the car for good), which stays a mover to keep clear of
        const bool oncoming_traffic = opposed && a.kind != Actor::object && !a.parked;
        // and traffic going the ego's way, for changing into a lane that runs its way
        if (aligned && a.kind != Actor::object && a.kind != Actor::walker && !a.parked) p.along.push_back(k);
        if (a.stays_out) {  // nothing to the ego, unless it goes into that car's lane
            add_circles(tr, project, opt.static_margin, p.stay_out);
            if (oncoming_traffic) p.oncoming.push_back(k);
            continue;
        }
        // across the route now, by its heading; but not a car that is turning into the route's lane, along it by the
        // end of its track (one just in from a side road: a lead, or behind the ego, not a crosser "to inf")
        const bool vehicle_kind = a.kind == Actor::vehicle || a.kind == Actor::bike;
        const bool turns_in = vehicle_kind && !a.parked && tr.cos_end > 0.5 && tr.speed > 1.0;
        bool crossing_kind = a.kind == Actor::walker || (!aligned && !opposed);
        const bool ahead_now = tr.s[0] - tr.ext_s[0] > front0 - 0.5;
        const bool behind_now = tr.s[0] + tr.ext_s[0] < rear0;  // all of it
        const double reach = a.kind == Actor::object || a.parked ? opt.blocker_overlap : 0.0;  // into the lane
        const bool in_now = in_lane(p.section(tr.s[0]), tr.e[0], tr.ext_e[0] - reach);
        // the samples in the lane, not all behind the car
        std::vector<size_t> inside;
        for (size_t i = 0; i < n; ++i)
            if (in_lane(p.section(tr.s[i]), tr.e[i], tr.ext_e[i] - reach) && tr.s[i] + tr.ext_s[i] > rear0) inside.push_back(i);
        // One coming the other way that goes through the lane and out of its side again, still ahead of the ego's rear,
        // crosses the path: where the route turns left across the oncoming lane (Bench2Drive route 10: a stream at
        // 10 m/s), the oncoming car near the bend reads as opposed by its heading now, and was a lead coming the wrong
        // way: every plan backed away from it (v -1 m/s) and no gap could be taken. Its window in the lane is what
        // matters, as for any crosser (PDM-Lite: whether the boxes meet). One head-on in the lane leaves it only by
        // passing behind the ego, and stays a lead.
        if (opposed && vehicle_kind && !a.parked && !inside.empty() && inside.back() + 1 < n) {
            const size_t j = inside.back() + 1;
            const double end = std::min(project.s_hi, project.route.length()) - 0.1;  // past it, samples are clamped
            if (tr.s[j] + tr.ext_s[j] > rear0 && tr.s[j] < end && !in_lane(p.section(tr.s[j]), tr.e[j], tr.ext_e[j]))
                crossing_kind = true;
        }

        // A parked car or an object wholly left of the car's body is on the far side of the road, whatever the band
        // takes in: where SimLingo's path changes lane the band takes in both lanes, and on route 4 the cars parked
        // opposite became blockers, to stay behind (base waited through clear gaps) and to go round (a row of them
        // 80 m long to be clear of, so any oncoming car called the overtake off). Kept clear of, never followed.
        const bool still_kind = a.kind == Actor::object || a.parked;
        const bool far_side = still_kind && tr.e[0] - tr.ext_e[0] > z0[IE] + 0.5 * body.width + 0.3;
        // Nor is one that leaves the car room past it within the band: where the band takes in two lanes (SimLingo
        // changing lane), a car parked in one leaves the other free. Route 1: it held the car behind it for good,
        // waiting to go round into the lane beyond the band, which is oncoming. Kept clear of, as an edge or circles.
        // Only room in lanes running the car's way counts: room in an oncoming lane the band takes in is a borrow,
        // to be judged on the oncoming traffic (nmpc/constraint/overtake), or the car follows SimLingo into it unchecked.
        const LaneSection& here = p.section(tr.s[0]);
        const auto [way_lo, way_hi] = way_band(here);
        const double room = way_lo >= way_hi ? 0.0
                            : std::max(way_hi - (tr.e[0] + tr.ext_e[0]), (tr.e[0] - tr.ext_e[0]) - way_lo);
        const bool room_beside = still_kind && in_now && !far_side && room >= body.width + 2.0 * (opt.static_margin + 0.3);
        if (far_side || room_beside) inside.clear();
        if (room_beside) p.notes.push_back(fmt("parked at s %.1f m, room beside it", tr.s[0]));
        // A car coming in from a side road to go on along the route (off to the side now, a crosser by its heading or
        // more than a lane away; in the lane to the end of its track, moving along it): the stream at a junction
        // (Bench2Drive route 8: cars at 13 m/s every 25 m down the lane the ego turns right into). As a crosser it
        // held the lane "to inf" and the ego waited for good; as a cut-in it was a lead and nothing more, though the
        // ego may be the one in its way.
        bool merges = false;
        // (Samples past the end of the stretch of path projected onto are clamped to its end, off to the side: they
        // say nothing of the lane. Route 8: predicted 8 s, the stream runs on past the route's end after the turn.)
        const double path_end = std::min(project.s_hi, project.route.length()) - 0.1;
        size_t n_on = n;
        while (n_on > 1 && tr.s[n_on - 1] >= path_end) --n_on;
        const bool stays_in = !inside.empty() && inside.back() >= n_on - 1;
        // One that joins the lane behind the ego (where it comes in is behind the ego's rear: the ego is past the
        // junction, or the car is following it from beyond the path's start) is nothing to the ego until it is in the
        // lane behind it, and then a car following.
        if (turns_in && !in_now) {
            size_t i_in = n;
            for (size_t i = 0; i < n && i_in == n; ++i)
                if (in_lane(p.section(tr.s[i]), tr.e[i], tr.ext_e[i])) i_in = i;
            if (i_in < n && tr.s[i_in] + tr.ext_s[i_in] < rear0) {
                if (crossing_kind || std::fabs(tr.e[0]) > 5.0) p.joining.push_back({k, tr.t[i_in]});
                continue;
            }
        }
        if (turns_in && stays_in && in_now) crossing_kind = false;
        if (turns_in && stays_in && !in_now && (crossing_kind || std::fabs(tr.e[0]) > 5.0)) {
            const size_t i0 = inside.front();
            const double along = tr.speed * tr.cos_end;
            {
                merges = true;
                Merger m;
                // when it comes in, between the last sample out of the lane and the first in it (the samples are
                // 0.25 s apart, 3 m of a stream at 13 m/s: too coarse to judge a gap of 15 m on)
                double t_in = tr.t[i0];
                if (i0 > 0) {
                    double lo = 0.0, hi = 1.0;
                    for (int it = 0; it < 6; ++it) {
                        const double w = 0.5 * (lo + hi);
                        const double s = (1.0 - w) * tr.s[i0 - 1] + w * tr.s[i0], e = (1.0 - w) * tr.e[i0 - 1] + w * tr.e[i0];
                        (in_lane(p.section(s), e, tr.ext_e[i0]) ? hi : lo) = w;
                    }
                    t_in = tr.t[i0 - 1] + hi * (tr.t[i0] - tr.t[i0 - 1]);
                }
                m.id = a.id, m.track = k, m.t_in = t_in, m.s_in = tr.s[i0] - tr.ext_s[i0], m.speed = along;
                for (size_t i = 0; i < n; ++i) {
                    m.lead.t.push_back(tr.t[i]);
                    m.lead.s_rear.push_back(tr.s[i] - tr.ext_s[i] + (i < i0 ? 300.0 : 0.0));
                }
                p.mergers.push_back(std::move(m));
                p.notes.push_back(fmt("merging in at %.1f s at s %.1f m, %.1f m/s", t_in, tr.s[i0] - tr.ext_s[i0], along));
            }
        }
        // One wholly behind the car and in line with it is behind it, not one being passed: a car queued behind the ego
        // at a red light (still long enough to count as parked) was a blocker "until passed" once the ego stood within
        // 3 m of it, and the ego waited to go round it for good (routes 59 and 182, after backing up for a merge's run-up)
        const bool in_line_behind = behind_now && std::fabs(tr.e[0] - z0[IE]) < tr.ext_e[0] + 0.5 * body.width;
        if (merges) {
        } else if (still_kind && in_now && !far_side && !room_beside && !in_line_behind &&
                   tr.s[0] + tr.ext_s[0] > rear0 - 3.0) {  // until passed
            p.blockers.push_back({tr.s[0] - tr.ext_s[0], tr.s[0] + tr.ext_s[0], k});
            p.notes.push_back(fmt("blocker at s %.1f m", tr.s[0]));
        } else if (crossing_kind && !inside.empty()) {
            Crosser c{a.id, tr.t[inside.front()], inside.back() == n - 1 ? INF : tr.t[inside.back()], INF, -INF};
            for (size_t i : inside) c.s_lo = std::min(c.s_lo, tr.s[i] - tr.ext_s[i]), c.s_hi = std::max(c.s_hi, tr.s[i] + tr.ext_s[i]);
            p.crossers.push_back(c);
            p.notes.push_back(fmt("crosser in the lane from %.1f s to %.1f s at s %.1f m", c.t_in, c.t_out, c.s_lo));
        } else if (!crossing_kind && !inside.empty() && !behind_now && (ahead_now || !in_now) &&
                   // not one coming the other way into the lane no further on than the ego's front is now: by then
                   // the ego has moved on, and as a lead it is behind it (launch2_r10, 16.1 s: across the oncoming
                   // lane in the turn, an oncoming car on the new road clipping the lane at the corner at 2 s was a
                   // lead from then, the plan braked to -1 m/s, and the car it crossed ahead of hit it). Kept clear
                   // of in space and time, as circles.
                   !(opposed && !in_now && tr.s[inside.front()] - tr.ext_s[inside.front()] < front0)) {
            // a lead (or, opposed, one coming the wrong way down the lane); one cutting in counts from when it does.
            // Not one behind the car: reaching where the car is now is not cutting in, the car will have moved on.
            // One that overtakes and cuts in counts once it is level.
            Lead lead;
            const double t_in = tr.t[inside.front()];
            for (size_t i = 0; i < n; ++i) {
                lead.t.push_back(tr.t[i]);
                lead.s_rear.push_back(tr.s[i] - tr.ext_s[i] + (tr.t[i] < t_in ? 300.0 : 0.0));
            }
            p.leads.push_back(std::move(lead));
            // one coming the wrong way down the path is oncoming traffic all the same: SimLingo's path swings into
            // the other lane before the car does, and the oncoming car on it went unseen by the clear check (route 4,
            // a borrow begun with it 50 m off at 10 m/s; the car stopped half across and was struck)
            if (oncoming_traffic) p.oncoming.push_back(k);
            if (!in_now) p.notes.push_back(fmt("cut-in from %.1f s at s %.1f m", t_in, tr.s[0]));
        } else if (vehicle_kind && !a.parked && aligned && in_now && behind_now) {
            // following in the ego's lane: its own to keep its distance, not something to steer clear of (a stream's
            // car behind the ego after a merge: its circles, driven on through the ego, sent the plan off the road)
        } else {
            add_circles(tr, project, opt.static_margin, p.movers);
            // beside the lane, a parked car's door may open into it (not one in the lane: that one is gone round)
            if (tr.door && !in_now && !far_side) add_door(tr, project, opt.door_reach, opt.static_margin, p.movers);
            if (still_kind) p.still.push_back(k);
            else add_circles(tr, project, opt.static_margin, p.moving);
            if (oncoming_traffic) p.oncoming.push_back(k);
        }
    }

}

}  // namespace ex
