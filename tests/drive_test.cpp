#include "drive.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {

void near(double actual, double expected) {
    if (std::abs(actual - expected) > 1e-9 || !std::isfinite(actual)) {
        std::cerr << "expected " << expected << ", got " << actual << '\n';
        throw std::runtime_error("unexpected numeric result");
    }
}

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

}  // namespace

int main() {
    constexpr etsim::Geometry geometry{0.025, 0.125};
    etsim::Odometry odom(geometry, {3.0, -2.0});
    const auto speeds = odom.update({7.0, 2.0}, 0.5);
    near(odom.pose().x, 0.10);
    near(odom.pose().y, 0.0);
    near(speeds.left, 8.0);
    near(speeds.right, 8.0);
    odom.update({5.0, 0.0}, 0.5);
    near(odom.pose().x, 0.05);
    odom.update({2.5, 2.5}, 0.5);
    near(odom.pose().heading, 1.0);
    near(odom.pose().x, 0.05);
    near(odom.pose().y, 0.0);

    etsim::Odometry arc(geometry, {0.0, 0.0});
    arc.update({2.0, 7.0}, 1.0);
    near(arc.pose().x, 0.1125 * std::sin(1.0));
    near(arc.pose().y, 0.1125 * (1.0 - std::cos(1.0)));

    etsim::Odometry simulated(geometry, {0.0, 0.0});
    etsim::BasicManeuvers maneuvers(geometry, 5.0);
    require(maneuvers.update(0.0, simulated).brake, "settling must brake");
    auto command = maneuvers.update(0.4, simulated);
    require(std::string_view(command.phase) == "forward", "expected forward");
    near(command.velocity.left, 5.0);
    near(command.velocity.right, 5.0);
    simulated.update({16.0, 16.0}, 1.0);
    require(maneuvers.update(1.4, simulated).brake, "expected brake after forward");
    command = maneuvers.update(2.0, simulated);
    require(command.velocity.left < 0.0 && command.velocity.right < 0.0, "expected reverse");
    simulated.update({7.2, 7.2}, 1.0);
    require(maneuvers.update(3.0, simulated).brake, "expected brake after reverse");
    command = maneuvers.update(3.5, simulated);
    require(command.velocity.left < 0.0 && command.velocity.right > 0.0, "expected left turn");
    const double quarterTurnWheel = std::acos(-1.0) * geometry.track / (4.0 * geometry.radius);
    simulated.update({7.2 - quarterTurnWheel, 7.2 + quarterTurnWheel}, 1.0);
    require(maneuvers.update(4.5, simulated).brake, "expected brake after turn");
    require(maneuvers.update(5.0, simulated).complete, "expected completion");

    etsim::BasicManeuvers blocked(geometry, 5.0);
    blocked.update(0.4, simulated);
    try {
        blocked.update(10.5, simulated);
    } catch (const std::runtime_error&) {
        return 0;
    }
    throw std::runtime_error("a blocked run must time out");
}
