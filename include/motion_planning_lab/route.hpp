#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace motion_planning_lab {
using Point = std::pair<double, double>;
struct Track {
    std::int64_t id;
    Point position;
    std::vector<Point> forecast;
    bool moving;
};
struct Route {
    std::string decision;
    Point waypoint;
    std::optional<std::int64_t> hazard = std::nullopt;
};

// Fixed-heading warehouse cart. One instance per trial, world-frame inputs in metres.
class RoutePlanner {
    bool memory_;
    std::optional<int> passed_;
    std::optional<Point> box_;
    int side_ = 1;

    static void validate(Point p) {
        if (!std::isfinite(p.first) || !std::isfinite(p.second))
            throw std::invalid_argument("Non-finite route point");
    }
    static double distance(Point a, Point b) {
        return std::hypot(a.first - b.first, a.second - b.second);
    }
public:
    explicit RoutePlanner(bool pass_memory = false) : memory_(pass_memory) {}
    std::optional<Point> box() const { return box_; }

    Route plan(Point xy, Point goal, std::span<const Track> tracks, double margin) {
        validate(xy);
        validate(goal);
        if (!std::isfinite(margin) || margin < 0)
            throw std::invalid_argument("Invalid belief margin");
        for (const auto& track : tracks) {
            validate(track.position);
            for (Point p : track.forecast) validate(p);
        }
        if (distance(xy, goal) < 0.13) return {"arrived", xy};
        const int dir = goal.first >= xy.first ? 1 : -1;
        for (const auto& track : tracks) {
            const auto p = track.position;
            if (!track.moving && !track.forecast.empty() && std::abs(p.second) < 0.9 &&
                (!box_ || distance(*box_, p) < 1.3)) {
                if (!box_) side_ = xy.second >= p.second - 0.25 ? 1 : -1;
                box_ = p;
            }
        }
        Route route{"continue", goal};
        if (box_) {
            const auto [bx, by] = *box_;
            const double ahead = (bx - xy.first) * dir;
            if (memory_) {
                if (passed_ != dir || ahead > -1.0 || margin >= 0.2) passed_.reset();
                if (ahead <= -1.55 && margin < 0.2) passed_ = dir;
            }
            if (!passed_ && ahead > -1.55 && ahead < 3.8 && (goal.first - bx)*dir > -1.25) {
                const double near = bx - dir * 1.42;
                double x = (near - xy.first)*dir > 0.15 ? near : bx + dir * 1.58;
                if (memory_ && ahead <= 0 && (goal.first - x)*dir > 0) x = goal.first;
                route = {"detour", {x, std::clamp(by + side_*(1.23+margin), -1.95, 1.95)}};
            }
        }
        const double length = std::max(1e-5, distance(xy, route.waypoint));
        const double ux = (route.waypoint.first - xy.first) / length;
        const double uy = (route.waypoint.second - xy.second) / length;
        const auto conflict = [&](Point p) {
            const double dx = p.first - xy.first, dy = p.second - xy.second;
            const double along = dx * ux + dy * uy;
            return along > -0.1 && along < std::min(1.55, length + 0.4) &&
                   std::abs(dx * uy - dy * ux) < 0.67 + margin;
        };
        for (const auto& track : tracks) {
            if (!track.moving && !track.forecast.empty()) continue;
            if (conflict(track.position) ||
                std::any_of(track.forecast.begin(), track.forecast.end(), conflict))
                return {"yield", xy, track.id};
        }
        return route;
    }
};
}  // namespace motion_planning_lab
