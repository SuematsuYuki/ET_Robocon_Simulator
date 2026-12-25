#pragma once

#include "sensor_model.hpp"

#include <memory>

namespace webots {
class Robot;
}

namespace etsim {

struct WebotsSpikeState;

struct SensorTrial {
    uint32_t seed = sensorParameters.seed;
    double colorNoisePct = 0.0;
};

class WebotsSpikeRuntime {
public:
    WebotsSpikeRuntime(webots::Robot& robot, int periodMs, bool averageColor, bool specifications,
                       SensorTrial trial = {});
    ~WebotsSpikeRuntime();

    double maxWheelSpeed() const;
    const RawSensorReadings& rawReadings() const;

private:
    std::unique_ptr<WebotsSpikeState> state_;
};

}  // namespace etsim
