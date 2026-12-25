#pragma once

#include "drive.hpp"
#include "line_trace.hpp"

#include <spike/pup/motor.h>
#include <spike/pup/colorsensor.h>

#include <array>

namespace etsim {

// 仮想走行体の標準配線。実機と共用するときは実際の接続と正回転方向に合わせる。
struct SpikePorts {
    pbio_port_id_t left = PBIO_PORT_ID_B;
    pbio_port_id_t right = PBIO_PORT_ID_A;
    pbio_port_id_t arm = PBIO_PORT_ID_C;
    pbio_port_id_t force = PBIO_PORT_ID_D;
    pbio_port_id_t color = PBIO_PORT_ID_E;
    pbio_port_id_t distance = PBIO_PORT_ID_F;
    pup_direction_t leftForward = PUP_DIRECTION_COUNTERCLOCKWISE;
    pup_direction_t rightForward = PUP_DIRECTION_CLOCKWISE;
};

struct SpikeReadings {
    Wheels angles;
    Wheels speeds;
    GroundColor ground;
    double reflection;
    double distance;
    std::array<double, 3> gyro;
    std::array<double, 3> acceleration;
    double force;
    bool touched;
    double armAngle;
};

class SpikeRobot {
public:
    explicit SpikeRobot(SpikePorts ports = {});
    SpikeReadings read() const;
    void apply(const DriveCommand& command) const;

private:
    pup_motor_t* left_;
    pup_motor_t* right_;
    pup_motor_t* arm_;
    pup_device_t* color_;
    pup_device_t* distance_;
    pup_device_t* force_;
};

}  // namespace etsim
