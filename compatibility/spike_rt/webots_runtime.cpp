#include "webots_runtime.hpp"
#include "spike_robot.hpp"

#include <kernel.h>
#undef alignof  // ASP3 の GCC 用マクロから C++17 のキーワードを戻す。
#include <spike/hub/imu.h>
#include <spike/pup/forcesensor.h>
#include <spike/pup/ultrasonicsensor.h>

#include <webots/Accelerometer.hpp>
#include <webots/Brake.hpp>
#include <webots/Camera.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Robot.hpp>
#include <webots/TouchSensor.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>

struct _pup_device_t {};

namespace etsim {
namespace {

constexpr double radPerDegree = 3.14159265358979323846 / 180.0;

class VirtualMotor {
public:
    VirtualMotor(webots::Robot& robot, const std::string& name, int period, pup_direction_t direction)
        : motor(robot.getMotor(name + " motor")), encoder(robot.getPositionSensor(name + " encoder")),
          brake(name == "arm" ? nullptr : robot.getBrake(name + " brake")), forward(direction) {
        if (!motor || !encoder || (name != "arm" && !brake)) {
            throw std::runtime_error("missing Webots devices for " + name);
        }
        encoder->enable(period);
        if (brake) {
            coast(0.06);
        }
    }

    void enableDrive() {
        if (brake) {
            brake->setDampingConstant(0.0);
        }
        motor->setAvailableTorque(motor->getMaxTorque());
    }

    void coast(double damping) {
        motor->setPosition(std::numeric_limits<double>::infinity());
        motor->setAvailableTorque(0.0);
        motor->setVelocity(0.0);
        if (brake) {
            brake->setDampingConstant(damping);
        }
    }

    void sample(double dt) {
        const auto measured = encoder->getValue();
        rate = sampled ? (measured - angle) / dt : 0.0;
        angle = measured;
        sampled = true;
    }

    pup_motor_t handle{};
    webots::Motor* motor;
    webots::PositionSensor* encoder;
    webots::Brake* brake;
    pup_direction_t forward;
    double angle = 0.0;
    double rate = 0.0;
    double zero = 0.0;
    int sign = 1;
    bool sampled = false;
    bool configured = false;
};

}  // namespace

struct WebotsSpikeState {
    WebotsSpikeState(webots::Robot& robot, int periodMs, bool averageColor, bool specifications, SensorTrial trial)
        : robot(robot), periodMs(periodMs), averageColor(averageColor), specifications(specifications),
          peripheralPeriodMs(specifications ? sensorParameters.peripheralPeriodMs : periodMs),
          motors{VirtualMotor(robot, "left", peripheralPeriodMs, ports.leftForward),
                 VirtualMotor(robot, "right", peripheralPeriodMs, ports.rightForward),
                 VirtualMotor(robot, "arm", peripheralPeriodMs, PUP_DIRECTION_CLOCKWISE)},
          color(robot.getCamera("ground color")), distance(robot.getDistanceSensor("front distance")),
          force(robot.getTouchSensor("side force")), gyro(robot.getGyro("hub gyro")),
          acceleration(robot.getAccelerometer("hub accelerometer")), trial(trial), random(trial.seed),
          colorRandom(trial.seed) {
        if (!color || !distance || !force || !gyro || !acceleration) {
            throw std::runtime_error("missing Re-HackS Webots sensors");
        }
        color->enable(peripheralPeriodMs);
        distance->enable(peripheralPeriodMs);
        force->enable(peripheralPeriodMs);
        gyro->enable(periodMs);
        acceleration->enable(periodMs);
    }

    std::array<double, 3> readRgb() const {
        const auto* image = color->getImage();
        if (!image) {
            return {};
        }
        const int width = color->getWidth();
        const int height = color->getHeight();
        const int left = averageColor ? 0 : width / 2;
        const int top = averageColor ? 0 : height / 2;
        const int columns = averageColor ? width : 1;
        const int rows = averageColor ? height : 1;
        std::array<double, 3> channels{};
        for (int y = top; y < top + rows; ++y) {
            for (int x = left; x < left + columns; ++x) {
                channels[0] += webots::Camera::imageGetRed(image, width, x, y);
                channels[1] += webots::Camera::imageGetGreen(image, width, x, y);
                channels[2] += webots::Camera::imageGetBlue(image, width, x, y);
            }
        }
        for (auto& value : channels) value /= rows * columns;
        return channels;
    }

    double noise(double stdDev) {
        return stdDev == 0.0 ? 0.0 : normal(random) * stdDev;
    }

    void acquire() {
        const auto& settings = sensorParameters;
        const double time = robot.getTime();
        raw.imuTime = time;
        for (std::size_t i = 0; i < 3; ++i) {
            raw.gyro[i] = gyro->getValues()[i];
            raw.acceleration[i] = acceleration->getValues()[i];
            const double degrees = raw.gyro[i] / radPerDegree;
            const double milliAcceleration = raw.acceleration[i] * 1000.0;
            gyroDps[i] = specifications
                ? quantizeSensor(degrees + settings.gyroBiasDps[i] + noise(settings.gyroNoiseDps),
                                 settings.gyroStepDps, settings.gyroLimitDps)
                : degrees;
            accelMmS2[i] = specifications
                ? quantizeSensor(milliAcceleration + settings.accelBiasMmS2[i] + noise(settings.accelNoiseMmS2),
                                 settings.accelStepMmS2, settings.accelLimitMmS2)
                : milliAcceleration;
        }

        ++steps;
        if (steps % (peripheralPeriodMs / periodMs) != 0) return;
        // API の再読込ではサンプルやノイズを更新しない。次のデバイス周期まで保持する。
        raw.peripheralTime = time;
        for (auto& motor : motors) motor.sample(peripheralPeriodMs / 1000.0);
        raw.leftEncoder = motors[0].angle;
        raw.rightEncoder = motors[1].angle;
        raw.rgb = readRgb();
        raw.distance = distance->getValue();
        raw.force = force->getValue();

        // RGBに共通の明るさノイズを加え、同じサンプルからRGBと反射率を返す。
        const double offset = trial.colorNoisePct == 0.0 ? 0.0 : colorNormal(colorRandom) * trial.colorNoisePct * 2.55;
        const auto code = [offset](double value) {
            return static_cast<uint16_t>(std::lround(std::clamp(value + offset, 0.0, 255.0) * 1023.0 / 255.0));
        };
        sampledRgb = {code(raw.rgb[0]), code(raw.rgb[1]), code(raw.rgb[2])};
        distanceMm = specifications ? nominalDistanceMm(raw.distance, noise(settings.distanceNoiseM))
                                    : std::lround(raw.distance * 1000.0);
        forceN = specifications ? nominalForceN(raw.force + noise(settings.forceNoiseN)) : raw.force;
    }

    webots::Robot& robot;
    const int periodMs;
    const bool averageColor;
    const bool specifications;
    const int peripheralPeriodMs;
    const SpikePorts ports;
    std::array<VirtualMotor, 3> motors;
    webots::Camera* color;
    webots::DistanceSensor* distance;
    webots::TouchSensor* force;
    webots::Gyro* gyro;
    webots::Accelerometer* acceleration;
    pup_device_t colorHandle;
    pup_device_t distanceHandle;
    pup_device_t forceHandle;
    bool imuReady = false;
    uint64_t steps = 0;
    RawSensorReadings raw;
    pup_color_rgb_t sampledRgb{};
    std::array<double, 3> gyroDps{};
    std::array<double, 3> accelMmS2{};
    int32_t distanceMm = 0;
    double forceN = 0.0;
    const SensorTrial trial;
    std::mt19937 random;
    std::normal_distribution<double> normal;
    std::mt19937 colorRandom;
    std::normal_distribution<double> colorNormal;
};

namespace {

// SPIKE-RT の C API はグローバル。Webots のコントローラープロセスは車体ごとに独立している。
WebotsSpikeState* active = nullptr;

VirtualMotor* motorFromHandle(pup_motor_t* handle) {
    if (!active) {
        return nullptr;
    }
    for (auto& motor : active->motors) {
        if (handle == &motor.handle) {
            return &motor;
        }
    }
    return nullptr;
}

template <typename Action>
pbio_error_t commandMotor(pup_motor_t* handle, Action action) {
    auto* motor = motorFromHandle(handle);
    if (!motor) {
        return PBIO_ERROR_NO_DEV;
    }
    if (!motor->configured) {
        return PBIO_ERROR_INVALID_OP;
    }
    action(*motor);
    return PBIO_SUCCESS;
}

}  // namespace

WebotsSpikeRuntime::WebotsSpikeRuntime(webots::Robot& robot, int periodMs, bool averageColor, bool specifications,
                                       SensorTrial trial) {
    if (active || periodMs <= 0) {
        throw std::runtime_error("invalid Webots SPIKE-RT runtime configuration");
    }
    if (specifications && (sensorParameters.peripheralPeriodMs % periodMs != 0
                          || sensorParameters.controlPeriodMs % periodMs != 0)) {
        throw std::runtime_error("sensor and control periods must be multiples of the physics step");
    }
    state_ = std::make_unique<WebotsSpikeState>(robot, periodMs, averageColor, specifications, trial);
    active = state_.get();
}

WebotsSpikeRuntime::~WebotsSpikeRuntime() {
    active = nullptr;
}

double WebotsSpikeRuntime::maxWheelSpeed() const {
    return std::min(state_->motors[0].motor->getMaxVelocity(), state_->motors[1].motor->getMaxVelocity());
}

const RawSensorReadings& WebotsSpikeRuntime::rawReadings() const {
    return state_->raw;
}

}  // namespace etsim

using etsim::active;
using etsim::commandMotor;
using etsim::motorFromHandle;
using etsim::radPerDegree;

extern "C" {

pup_motor_t* pup_motor_get_device(pbio_port_id_t port) {
    if (!active) {
        return nullptr;
    }
    const auto& ports = active->ports;
    if (port == ports.left) return &active->motors[0].handle;
    if (port == ports.right) return &active->motors[1].handle;
    if (port == ports.arm) return &active->motors[2].handle;
    return nullptr;
}

pbio_error_t pup_motor_setup(pup_motor_t* handle, pup_direction_t direction, bool reset_count) {
    auto* motor = motorFromHandle(handle);
    if (!motor) return PBIO_ERROR_NO_DEV;
    if (direction != PUP_DIRECTION_CLOCKWISE && direction != PUP_DIRECTION_COUNTERCLOCKWISE) {
        return PBIO_ERROR_INVALID_ARG;
    }
    if (!motor->sampled) return PBIO_ERROR_AGAIN;
    motor->sign = direction == motor->forward ? 1 : -1;
    if (reset_count) motor->zero = motor->angle;
    motor->configured = true;
    return PBIO_SUCCESS;
}

pbio_error_t pup_motor_reset_count(pup_motor_t* handle) {
    return commandMotor(handle, [](auto& motor) { motor.zero = motor.angle; });
}

int32_t pup_motor_get_count(pup_motor_t* handle) {
    const auto* m = motorFromHandle(handle);
    return m && m->configured ? std::lround(m->sign * (m->angle - m->zero) / radPerDegree) : 0;
}

int32_t pup_motor_get_speed(pup_motor_t* handle) {
    const auto* m = motorFromHandle(handle);
    return m && m->configured ? std::lround(m->sign * m->rate / radPerDegree) : 0;
}

pbio_error_t pup_motor_set_speed(pup_motor_t* handle, int speed) {
    return commandMotor(handle, [speed](auto& m) {
        m.enableDrive();
        m.motor->setPosition(std::numeric_limits<double>::infinity());
        const double limit = m.motor->getMaxVelocity();
        m.motor->setVelocity(std::clamp(m.sign * radPerDegree * speed, -limit, limit));
    });
}

pbio_error_t pup_motor_stop(pup_motor_t* handle) {
    return commandMotor(handle, [](auto& m) { m.coast(0.0); });
}

pbio_error_t pup_motor_brake(pup_motor_t* handle) {
    return commandMotor(handle, [](auto& m) { m.coast(0.06); });
}

pbio_error_t pup_motor_hold(pup_motor_t* handle) {
    return commandMotor(handle, [](auto& m) {
        m.enableDrive();
        m.motor->setVelocity(m.motor->getMaxVelocity());
        m.motor->setPosition(m.angle);
    });
}

pup_device_t* pup_color_sensor_get_device(pbio_port_id_t port) {
    return active && port == active->ports.color ? &active->colorHandle : nullptr;
}

pup_color_rgb_t pup_color_sensor_rgb(pup_device_t* device) {
    return active && device == &active->colorHandle ? active->sampledRgb : pup_color_rgb_t{};
}

int32_t pup_color_sensor_reflection(pup_device_t* device) {
    const auto rgb = pup_color_sensor_rgb(device);
    // RasPike-ART の公開実装と同様、10ビット RGB の平均を整数の百分率にする。
    return (rgb.r + rgb.g + rgb.b) * 100 / 3072;
}

pup_device_t* pup_ultrasonic_sensor_get_device(pbio_port_id_t port) {
    return active && port == active->ports.distance ? &active->distanceHandle : nullptr;
}

int32_t pup_ultrasonic_sensor_distance(pup_device_t* device) {
    return active && device == &active->distanceHandle ? active->distanceMm
                                                       : -PBIO_ERROR_NO_DEV;
}

pup_device_t* pup_force_sensor_get_device(pbio_port_id_t port) {
    return active && port == active->ports.force ? &active->forceHandle : nullptr;
}

float pup_force_sensor_force(pup_device_t* device) {
    return active && device == &active->forceHandle ? static_cast<float>(active->forceN) : 0.0f;
}

bool pup_force_sensor_touched(pup_device_t* device) {
    return active && device == &active->forceHandle && active->raw.force >= etsim::sensorParameters.touchThresholdN;
}

pbio_error_t hub_imu_init(void) {
    if (!active) return PBIO_ERROR_NO_DEV;
    active->imuReady = true;
    return PBIO_SUCCESS;
}

void hub_imu_get_angular_velocity(float values[3]) {
    for (int i = 0; i < 3; ++i) values[i] = active && active->imuReady ? static_cast<float>(active->gyroDps[i]) : 0.0f;
}

void hub_imu_get_acceleration(float values[3]) {
    for (int i = 0; i < 3; ++i) values[i] = active && active->imuReady ? static_cast<float>(active->accelMmS2[i]) : 0.0f;
}

ER get_tim(SYSTIM* time) noexcept {
    if (!active) return E_CTX;
    if (!time) return E_PAR;
    *time = static_cast<SYSTIM>(std::llround(active->robot.getTime() * 1000000.0));
    return E_OK;
}

ER dly_tsk(RELTIM delay) noexcept {
    if (!active) return E_CTX;
    // ASP3 の相対時間 [µs] を Webots の物理周期へ切り上げて進める。
    const auto tickUs = static_cast<uint64_t>(active->periodMs) * 1000;
    const auto steps = std::max<uint64_t>(1, (static_cast<uint64_t>(delay) + tickUs - 1) / tickUs);
    for (uint64_t i = 0; i < steps; ++i) {
        if (active->robot.step(active->periodMs) == -1) return E_RLWAI;
        active->acquire();
    }
    return E_OK;
}

}  // extern "C"
