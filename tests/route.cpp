#include <motion_planning_lab/route.hpp>
#include <cassert>

int main() {
    using namespace motion_planning_lab;
    RoutePlanner planner(true);
    const std::vector<Track> tracks{{1, {1, 0.75}, {}, true}};
    assert(planner.plan({0, 0}, {3, 0}, tracks, 0).decision == "continue");
    assert(planner.plan({0, 0}, {3, 0}, tracks, 0.1).hazard == 1);
    assert(planner.plan({3, 0}, {3, 0}, {}, 0).decision == "arrived");
}
