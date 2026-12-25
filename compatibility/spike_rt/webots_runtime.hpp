#pragma once

#include "sensor_model.hpp"

#include <memory>

namespace webots {
class Robot;
}

namespace etsim {

struct WebotsSpikeState;

class WebotsSpikeRuntime {
public:
    WebotsSpikeRuntime(webots::Robot& robot, int periodMs, bool averageColor, bool specifications);
    ~WebotsSpikeRuntime();

    double maxWheelSpeed() const;
    const RawSensorReadings& rawReadings() const;

private:
    std::unique_ptr<WebotsSpikeState> state_;
};

}  // namespace etsim
