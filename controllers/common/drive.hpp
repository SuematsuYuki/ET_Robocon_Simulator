#pragma once

#include <cstddef>

namespace etsim {

struct Geometry {
    double radius;
    double track;
};

struct Wheels {
    double left;
    double right;
};

struct Pose {
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
};

class Odometry {
public:
    Odometry(Geometry geometry, Wheels initialAngles);
    Wheels update(Wheels angles, double dt);
    const Pose& pose() const { return pose_; }
    double travel() const { return travel_; }

private:
    Geometry geometry_;
    Wheels previous_;
    Pose pose_;
    double travel_ = 0.0;
};

struct DriveCommand {
    const char* phase;
    Wheels velocity;
    bool brake;
    bool complete = false;
    double lineError = 0.0;
    double steering = 0.0;
};

class BasicManeuvers {
public:
    BasicManeuvers(Geometry geometry, double maxWheelSpeed);
    DriveCommand update(double time, const Odometry& odometry);

private:
    Geometry geometry_;
    double maxWheelSpeed_;
    std::size_t stage_ = 0;
    double startTime_ = 0.0;
    double startTravel_ = 0.0;
    double startHeading_ = 0.0;
};

}  // namespace etsim
