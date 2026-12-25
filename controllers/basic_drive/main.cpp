#include "drive.hpp"

#include <webots/Brake.hpp>
#include <webots/Camera.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>
#include <webots/TouchSensor.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

class WebotsWheel {
public:
    WebotsWheel(webots::Robot& robot, const std::string& side, int period)
        : motor_(robot.getMotor(side + " motor")),
          encoder_(robot.getPositionSensor(side + " encoder")),
          brake_(robot.getBrake(side + " brake")) {
        if (!motor_ || !encoder_ || !brake_) {
            throw std::runtime_error("missing Webots devices for " + side + " wheel");
        }
        encoder_->enable(period);
        motor_->setPosition(INFINITY);
        setVelocity(0.0, true);
    }

    double angle() const { return encoder_->getValue(); }
    double maxSpeed() const { return motor_->getMaxVelocity(); }

    void setVelocity(double speed, bool brake) {
        constexpr double brakeDamping = 0.06;
        brake_->setDampingConstant(brake ? brakeDamping : 0.0);
        motor_->setVelocity(speed);
    }

private:
    webots::Motor* motor_;
    webots::PositionSensor* encoder_;
    webots::Brake* brake_;
};

class ReHackSReadings {
public:
    ReHackSReadings(webots::Robot& robot, int period)
        : color_(robot.getCamera("ground color")), distance_(robot.getDistanceSensor("front distance")),
          gyro_(robot.getGyro("hub gyro")), force_(robot.getTouchSensor("side force")),
          arm_(robot.getPositionSensor("arm encoder")) {
        if (!color_ || !distance_ || !gyro_ || !force_ || !arm_) {
            throw std::runtime_error("missing Re-HackS devices");
        }
        color_->enable(period);
        distance_->enable(period);
        gyro_->enable(period);
        force_->enable(period);
        arm_->enable(period);
    }

    void write(std::ostream& csv) const {
        const auto* image = color_->getImage();
        if (!image) {
            throw std::runtime_error("missing ground color image");
        }
        const int width = color_->getWidth();
        const int x = width / 2;
        const int y = color_->getHeight() / 2;
        const int red = webots::Camera::imageGetRed(image, width, x, y);
        const int green = webots::Camera::imageGetGreen(image, width, x, y);
        const int blue = webots::Camera::imageGetBlue(image, width, x, y);
        const double reflectance = 100.0 * (0.2126 * red + 0.7152 * green + 0.0722 * blue) / 255.0;
        const auto* gyro = gyro_->getValues();
        csv << ',' << red << ',' << green << ',' << blue << ',' << reflectance
            << ',' << distance_->getValue() << ',' << gyro[0] << ',' << gyro[1] << ',' << gyro[2]
            << ',' << force_->getValue() << ',' << arm_->getValue() << '\n';
    }

private:
    webots::Camera* color_;
    webots::DistanceSensor* distance_;
    webots::Gyro* gyro_;
    webots::TouchSensor* force_;
    webots::PositionSensor* arm_;
};

etsim::Geometry readGeometry(const webots::Robot& robot) {
    std::istringstream config(robot.getCustomData());
    config.imbue(std::locale::classic());
    etsim::Geometry geometry{};
    if (!(config >> geometry.radius >> geometry.track) || !std::isfinite(geometry.radius)
        || !std::isfinite(geometry.track) || geometry.radius <= 0.0 || geometry.track <= 0.0) {
        throw std::runtime_error("invalid wheel radius or track width in Robot.customData");
    }
    return geometry;
}

void writeSample(std::ostream& csv, const webots::Node& robot, double time,
                 const etsim::DriveCommand& applied, const etsim::Pose& odom,
                 etsim::Wheels angles, etsim::Wheels speeds, const ReHackSReadings& sensors) {
    const auto* position = robot.getPosition();
    const auto* orientation = robot.getOrientation();
    const double yaw = std::atan2(orientation[3], orientation[0]);
    csv << time << ',' << applied.phase << ','
        << position[0] << ',' << position[1] << ',' << position[2] << ',' << yaw << ','
        << odom.x << ',' << odom.y << ',' << odom.heading << ','
        << angles.left << ',' << angles.right << ',' << speeds.left << ',' << speeds.right << ','
        << applied.velocity.left << ',' << applied.velocity.right;
    sensors.write(csv);
}

void run(webots::Supervisor& robot, bool quit) {
    const int period = static_cast<int>(robot.getBasicTimeStep());
    const double dt = period / 1000.0;
    const auto geometry = readGeometry(robot);
    auto* const self = robot.getSelf();
    if (!self) {
        throw std::runtime_error("basic_drive requires a Supervisor robot");
    }
    WebotsWheel left(robot, "left", period);
    WebotsWheel right(robot, "right", period);
    ReHackSReadings sensors(robot, period);
    etsim::BasicManeuvers maneuvers(geometry, std::min(left.maxSpeed(), right.maxSpeed()));

    const char* overrideLog = std::getenv("ET_SIM_LOG");
    const std::filesystem::path logPath = overrideLog ? overrideLog : "../../logs/basic_drive.csv";
    if (logPath.has_parent_path()) {
        std::filesystem::create_directories(logPath.parent_path());
    }
    std::ofstream csv;
    csv.exceptions(std::ios::failbit | std::ios::badbit);
    csv.open(logPath);
    csv.imbue(std::locale::classic());
    csv << std::fixed << std::setprecision(9)
        << "time_s,phase,true_x_m,true_y_m,true_z_m,true_yaw_rad,odom_x_m,odom_y_m,odom_yaw_rad,"
        << "left_encoder_rad,right_encoder_rad,left_speed_rad_s,right_speed_rad_s,"
        << "left_command_rad_s,right_command_rad_s,ground_r,ground_g,ground_b,ground_brightness_pct,"
        << "front_distance_m,hub_gyro_x_rad_s,hub_gyro_y_rad_s,hub_gyro_z_rad_s,side_force_n,arm_encoder_rad\n";

    if (robot.step(period) == -1) {
        return;
    }
    etsim::Odometry odometry(geometry, {left.angle(), right.angle()});
    etsim::DriveCommand applied{"settle", {0.0, 0.0}, true};
    do {
        const etsim::Wheels angles{left.angle(), right.angle()};
        if (!std::isfinite(angles.left) || !std::isfinite(angles.right)) {
            throw std::runtime_error("invalid Webots encoder sample");
        }
        const auto speeds = odometry.update(angles, dt);
        writeSample(csv, *self, robot.getTime(), applied, odometry.pose(), angles, speeds, sensors);
        if (applied.complete) {
            csv.close();
            std::cout << "Basic drive complete. CSV " << std::filesystem::absolute(logPath) << std::endl;
            if (quit) {
                robot.simulationQuit(EXIT_SUCCESS);
            }
            while (robot.step(period) != -1) {
            }
            return;
        }

        const auto next = maneuvers.update(robot.getTime(), odometry);
        if (next.brake != applied.brake || next.velocity.left != applied.velocity.left
            || next.velocity.right != applied.velocity.right) {
            left.setVelocity(next.velocity.left, next.brake);
            right.setVelocity(next.velocity.right, next.brake);
        }
        applied = next;
    } while (robot.step(period) != -1);
}

}  // namespace

int main() {
    webots::Supervisor robot;
    const char* quit = std::getenv("ET_SIM_QUIT");
    try {
        run(robot, quit && std::string(quit) == "1");
    } catch (const std::exception& error) {
        std::cerr << "basic_drive: " << error.what() << std::endl;
        robot.simulationQuit(EXIT_FAILURE);
        robot.step(static_cast<int>(robot.getBasicTimeStep()));
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
