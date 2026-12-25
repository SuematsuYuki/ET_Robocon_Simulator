#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace etsim {

// センサー仕様近似モード。許容誤差をそのままノイズの標準偏差にはしない。
struct SensorParameters {
    int controlPeriodMs = 8;
    int peripheralPeriodMs = 10;  // カラー・距離・フォース・エンコーダーの公称 100 Hz。
    double distanceMinM = 0.05;
    double distanceMaxM = 2.0;
    double forceMinN = 2.5;
    double forceMaxN = 10.0;
    double forceStepN = 0.1;
    double touchThresholdN = 0.75;  // メーカーの作動力の範囲の中点。実機で補正する。
    double gyroLimitDps = 2000.0;  // ローカル SDK の prime_hub_spike-rt 構成。
    double gyroStepDps = 0.070;
    double accelLimitMmS2 = 8.0 * 9810.0;
    double accelStepMmS2 = 0.244 * 9.81;
    std::array<double, 3> gyroBiasDps{};
    std::array<double, 3> accelBiasMmS2{};
    double gyroNoiseDps = 0.0;
    double accelNoiseMmS2 = 0.0;
    double distanceNoiseM = 0.0;
    double forceNoiseN = 0.0;
    unsigned seed = 2027;
};

inline constexpr SensorParameters sensorParameters{};

inline double quantizeSensor(double value, double step, double limit) {
    return std::clamp(std::round(value / step) * step, -limit, limit);
}

inline int32_t nominalDistanceMm(double rawM, double noiseM) {
    const auto& settings = sensorParameters;
    // Webots と同じ 2000 mm を範囲外の表示値とする。実機の無反応コードは別途確認する。
    const double distance = rawM < settings.distanceMinM || rawM >= settings.distanceMaxM
        ? settings.distanceMaxM
        : std::clamp(rawM + noiseM, settings.distanceMinM, settings.distanceMaxM);
    return std::lround(distance * 1000.0);
}

inline double nominalForceN(double loadN) {
    const auto& settings = sensorParameters;
    return loadN < settings.forceMinN ? 0.0 : quantizeSensor(loadN, settings.forceStepN, settings.forceMaxN);
}

struct RawSensorReadings {
    double peripheralTime = 0.0;
    double imuTime = 0.0;
    std::array<double, 3> rgb{};
    double distance = 0.0;
    double force = 0.0;
    std::array<double, 3> gyro{};
    std::array<double, 3> acceleration{};
    double leftEncoder = 0.0;
    double rightEncoder = 0.0;
};

}  // namespace etsim
