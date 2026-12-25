#include "spike_robot.hpp"

#include <spike/hub/imu.h>
#include <spike/pup/forcesensor.h>
#include <spike/pup/ultrasonicsensor.h>

#include <cmath>
#include <stdexcept>
#include <string>

namespace etsim {
namespace {

constexpr double radPerDegree = 3.14159265358979323846 / 180.0;
constexpr double rgb8PerRgb10 = 255.0 / 1023.0;

void check(pbio_error_t result, const char* api) {
    if (result != PBIO_SUCCESS) {
        throw std::runtime_error(std::string(api) + " failed (" + std::to_string(result) + ')');
    }
}

int degreesPerSecond(double radiansPerSecond) {
    return static_cast<int>(std::lround(radiansPerSecond / radPerDegree));
}

}  // namespace

SpikeRobot::SpikeRobot(SpikePorts ports)
    : left_(pup_motor_get_device(ports.left)), right_(pup_motor_get_device(ports.right)),
      arm_(pup_motor_get_device(ports.arm)), color_(pup_color_sensor_get_device(ports.color)),
      distance_(pup_ultrasonic_sensor_get_device(ports.distance)),
      force_(pup_force_sensor_get_device(ports.force)) {
    if (!left_ || !right_ || !arm_ || !color_ || !distance_ || !force_) {
        throw std::runtime_error("SPIKE-RT device missing; check the port assignments");
    }
    check(pup_motor_setup(left_, ports.leftForward, true), "pup_motor_setup(left)");
    check(pup_motor_setup(right_, ports.rightForward, true), "pup_motor_setup(right)");
    check(pup_motor_setup(arm_, PUP_DIRECTION_CLOCKWISE, true), "pup_motor_setup(arm)");
    check(pup_motor_hold(arm_), "pup_motor_hold(arm)");
    check(hub_imu_init(), "hub_imu_init");
}

SpikeReadings SpikeRobot::read() const {
    const auto rgb = pup_color_sensor_rgb(color_);
    float gyro[3]{};
    float acceleration[3]{};
    hub_imu_get_angular_velocity(gyro);
    hub_imu_get_acceleration(acceleration);
    // SPIKE-RT の度・mm 系の測定値を走行制御の rad・m 系に変換する。
    return {
        {pup_motor_get_count(left_) * radPerDegree, pup_motor_get_count(right_) * radPerDegree},
        {pup_motor_get_speed(left_) * radPerDegree, pup_motor_get_speed(right_) * radPerDegree},
        {rgb.r * rgb8PerRgb10, rgb.g * rgb8PerRgb10, rgb.b * rgb8PerRgb10},
        static_cast<double>(pup_color_sensor_reflection(color_)),
        pup_ultrasonic_sensor_distance(distance_) / 1000.0,
        {gyro[0] * radPerDegree, gyro[1] * radPerDegree, gyro[2] * radPerDegree},
        {acceleration[0] / 1000.0, acceleration[1] / 1000.0, acceleration[2] / 1000.0},
        pup_force_sensor_force(force_),
        pup_force_sensor_touched(force_),
        pup_motor_get_count(arm_) * radPerDegree,
    };
}

void SpikeRobot::apply(const DriveCommand& command) const {
    if (command.brake) {
        const auto left = pup_motor_brake(left_);
        const auto right = pup_motor_brake(right_);
        check(left, "pup_motor_brake(left)");
        check(right, "pup_motor_brake(right)");
        return;
    }
    const auto left = pup_motor_set_speed(left_, degreesPerSecond(command.velocity.left));
    const auto right = pup_motor_set_speed(right_, degreesPerSecond(command.velocity.right));
    if (left != PBIO_SUCCESS || right != PBIO_SUCCESS) {
        pup_motor_brake(left_);
        pup_motor_brake(right_);
        check(left, "pup_motor_set_speed(left)");
        check(right, "pup_motor_set_speed(right)");
    }
}

}  // namespace etsim
