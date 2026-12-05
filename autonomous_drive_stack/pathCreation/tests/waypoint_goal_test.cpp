#include "prove/waypoint_goal.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>

using prove::planning::Pose;
using prove::planning::WaypointGoalState;

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}

int main() {
    WaypointGoalState goals({{0, 0, 0}, {5, 0, 0.2}, {5, 5, 1.57}}, 3.0);
    check(goals.active() && goals.next_index() == 0, "first waypoint should be active initially");
    check(!goals.update(3.1, 0), "outside the 3 m radius must not advance");
    check(goals.update(1.0, 0), "within the first acceptance radius must advance");
    check(goals.active() && goals.next_index() == 1, "second waypoint should become active");
    // This sample lies within both remaining acceptance circles, so both are
    // consumed in one update rather than waiting for another localization tick.
    check(goals.update(5, 2.5), "a reached waypoint must advance");
    check(goals.complete(), "all reached waypoints should mark the sequence complete");
    check(!goals.update(5, 5), "completed sequences must remain complete");

    bool rejected = false;
    try { WaypointGoalState invalid({}, 0.0); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "zero radius must be rejected");
    std::cout << "Waypoint goal sequencing tests passed\n";
}
