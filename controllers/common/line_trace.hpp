#pragma once

#include "drive.hpp"

namespace etsim {

struct GroundColor {
    double red;
    double green;
    double blue;

    double brightness() const;
};

class LineTrace {
public:
    LineTrace(Geometry geometry, double maxWheelSpeed);
    DriveCommand update(double time, double dt, GroundColor ground);

private:
    DriveCommand move(const char* phase, double speed, double steering, double error) const;

    Geometry geometry_;
    double maxWheelSpeed_;
    bool foundEdge_ = false;
    double previousError_ = 0.0;
    double integral_ = 0.0;
    double derivative_ = 0.0;
    double markerTime_ = 0.0;
    double whiteTime_ = 0.0;
    double brakeSince_ = 0.0;
    const char* stopPhase_ = nullptr;
};

}  // namespace etsim
