#include "drive.hpp"
#include "line_trace.hpp"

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
#include <string_view>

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

    etsim::GroundColor groundColor(bool average) const {
        const auto* image = color_->getImage();
        if (!image) {
            throw std::runtime_error("missing ground color image");
        }
        const int width = color_->getWidth();
        const int height = color_->getHeight();
        const int left = average ? 0 : width / 2;
        const int top = average ? 0 : height / 2;
        const int columns = average ? width : 1;
        const int rows = average ? height : 1;
        etsim::GroundColor ground{};
        for (int y = top; y < top + rows; ++y) {
            for (int x = left; x < left + columns; ++x) {
                ground.red += webots::Camera::imageGetRed(image, width, x, y);
                ground.green += webots::Camera::imageGetGreen(image, width, x, y);
                ground.blue += webots::Camera::imageGetBlue(image, width, x, y);
            }
        }
        const int count = rows * columns;
        return {ground.red / count, ground.green / count, ground.blue / count};
    }

    void write(std::ostream& csv, etsim::GroundColor ground) const {
        const auto* gyro = gyro_->getValues();
        csv << ',' << static_cast<int>(ground.red) << ',' << static_cast<int>(ground.green)
            << ',' << static_cast<int>(ground.blue) << ',' << ground.brightness()
            << ',' << distance_->getValue() << ',' << gyro[0] << ',' << gyro[1] << ',' << gyro[2]
            << ',' << force_->getValue() << ',' << arm_->getValue();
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
                 etsim::Wheels angles, etsim::Wheels speeds, const ReHackSReadings& sensors,
                 etsim::GroundColor center, double traceBrightness) {
    const auto* position = robot.getPosition();
    const auto* orientation = robot.getOrientation();
    const double yaw = std::atan2(orientation[3], orientation[0]);
    csv << time << ',' << applied.phase << ','
        << position[0] << ',' << position[1] << ',' << position[2] << ',' << yaw << ','
        << odom.x << ',' << odom.y << ',' << odom.heading << ','
        << angles.left << ',' << angles.right << ',' << speeds.left << ',' << speeds.right << ','
        << applied.velocity.left << ',' << applied.velocity.right;
    sensors.write(csv, center);
    csv << ',' << traceBrightness << ',' << applied.lineError << ',' << applied.steering << '\n';
}

void writeTraceConsole(double time, const etsim::DriveCommand& applied, double brightness,
                       etsim::Wheels measured, double wheelRadius) {
    const double linearSpeed = wheelRadius * (measured.left + measured.right) / 2.0;
    std::cout << std::fixed << std::setprecision(2) << "[line trace] " << time << " s " << applied.phase
              << " | brightness=" << brightness << "% error=" << applied.lineError
              << " steer=" << applied.steering << " rad/s"
              << " | speed=" << std::setprecision(3) << linearSpeed << " m/s"
              << std::setprecision(2) << " | L/R cmd=" << applied.velocity.left << '/' << applied.velocity.right
              << " measured=" << measured.left << '/' << measured.right << " rad/s" << std::endl;
}

int run(webots::Supervisor& robot, bool quit, bool trace) {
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
    const double maxSpeed = std::min(left.maxSpeed(), right.maxSpeed());
    etsim::BasicManeuvers maneuvers(geometry, maxSpeed);
    etsim::LineTrace lineTrace(geometry, maxSpeed);

    const char* overrideLog = std::getenv("ET_SIM_LOG");
    const char* defaultLog = trace ? "../../logs/line_trace.csv" : "../../logs/basic_drive.csv";
    const std::filesystem::path logPath = overrideLog ? overrideLog : defaultLog;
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
        << "front_distance_m,hub_gyro_x_rad_s,hub_gyro_y_rad_s,hub_gyro_z_rad_s,side_force_n,arm_encoder_rad,"
        << "line_brightness_pct,line_error,line_steering_rad_s\n";

    if (robot.step(period) == -1) {
        return EXIT_SUCCESS;
    }
    etsim::Odometry odometry(geometry, {left.angle(), right.angle()});
    etsim::DriveCommand applied{trace ? "trace_settle" : "settle", {0.0, 0.0}, true};
    std::string_view lastLoggedPhase;
    double nextConsoleTime = 0.0;
    do {
        const etsim::Wheels angles{left.angle(), right.angle()};
        if (!std::isfinite(angles.left) || !std::isfinite(angles.right)) {
            throw std::runtime_error("invalid Webots encoder sample");
        }
        const auto speeds = odometry.update(angles, dt);
        const auto center = sensors.groundColor(false);
        const auto ground = trace ? sensors.groundColor(true) : center;
        const double time = robot.getTime();
        const double brightness = ground.brightness();
        writeSample(csv, *self, time, applied, odometry.pose(), angles, speeds, sensors, center, brightness);
        if (trace && (time >= nextConsoleTime || lastLoggedPhase != applied.phase || applied.complete)) {
            writeTraceConsole(time, applied, brightness, speeds, geometry.radius);
            lastLoggedPhase = applied.phase;
            nextConsoleTime = time + 1.0;
        }
        if (applied.complete) {
            csv.close();
            const bool success = !trace || std::string(applied.phase) == "trace_blue_stop";
            const int status = success ? EXIT_SUCCESS : EXIT_FAILURE;
            if (trace) {
                std::cout << "Line trace ended in " << applied.phase << ". CSV ";
            } else {
                std::cout << "Basic drive complete. CSV ";
            }
            std::cout << std::filesystem::absolute(logPath) << std::endl;
            if (quit) {
                robot.simulationQuit(status);
            }
            while (robot.step(period) != -1) {
            }
            return status;
        }

        const auto next = trace ? lineTrace.update(time, dt, ground) : maneuvers.update(time, odometry);
        if (next.brake != applied.brake || next.velocity.left != applied.velocity.left
            || next.velocity.right != applied.velocity.right) {
            left.setVelocity(next.velocity.left, next.brake);
            right.setVelocity(next.velocity.right, next.brake);
        }
        applied = next;
    } while (robot.step(period) != -1);
    return EXIT_SUCCESS;
}

}  // namespace

int main() {
    webots::Supervisor robot;
    const char* quit = std::getenv("ET_SIM_QUIT");
    const char* trace = std::getenv("ET_SIM_LINE_TRACE");
    try {
        return run(robot, quit && std::string(quit) == "1", trace && std::string(trace) == "1");
    } catch (const std::exception& error) {
        std::cerr << "basic_drive: " << error.what() << std::endl;
        robot.simulationQuit(EXIT_FAILURE);
        robot.step(static_cast<int>(robot.getBasicTimeStep()));
        return EXIT_FAILURE;
    }
}
