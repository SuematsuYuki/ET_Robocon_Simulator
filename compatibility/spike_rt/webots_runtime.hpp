#pragma once

#include <memory>

namespace webots {
class Robot;
}

namespace etsim {

struct WebotsSpikeState;

class WebotsSpikeRuntime {
public:
    WebotsSpikeRuntime(webots::Robot& robot, int periodMs, bool averageColor);
    ~WebotsSpikeRuntime();

    double maxWheelSpeed() const;

private:
    std::unique_ptr<WebotsSpikeState> state_;
};

}  // namespace etsim
