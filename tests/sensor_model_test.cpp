#include "sensor_model.hpp"

#include <cmath>
#include <iostream>

int main() {
    using etsim::nominalDistanceMm;
    using etsim::nominalForceN;
    if (nominalDistanceMm(0.049, 0.0) != 2000 || nominalDistanceMm(0.050, 0.0) != 50
        || nominalDistanceMm(0.5006, 0.0) != 501 || nominalDistanceMm(2.001, 0.0) != 2000) {
        std::cerr << "distance range or 1 mm resolution mismatch\n";
        return 1;
    }
    if (nominalForceN(2.49) != 0.0 || nominalForceN(2.5) != 2.5
        || std::abs(nominalForceN(2.56) - 2.6) > 1e-9 || nominalForceN(12.0) != 10.0) {
        std::cerr << "force threshold, resolution or saturation mismatch\n";
        return 1;
    }
    const auto& settings = etsim::sensorParameters;
    if (etsim::quantizeSensor(2100.0, settings.gyroStepDps, settings.gyroLimitDps) != 2000.0
        || etsim::quantizeSensor(-90000.0, settings.accelStepMmS2, settings.accelLimitMmS2) != -78480.0) {
        std::cerr << "IMU saturation mismatch\n";
        return 1;
    }
}
