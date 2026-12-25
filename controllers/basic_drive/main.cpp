#include "drive.hpp"
#include "line_trace.hpp"

#include "spike_robot.hpp"
#include "webots_runtime.hpp"

#include <kernel.h>
#undef alignof  // ASP3 の GCC 用マクロから C++17 のキーワードを戻す。
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>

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
                 const etsim::SpikeReadings& sample) {
    const auto* position = robot.getPosition();
    const auto* orientation = robot.getOrientation();
    const double yaw = std::atan2(orientation[3], orientation[0]);
    csv << time << ',' << applied.phase << ','
        << position[0] << ',' << position[1] << ',' << position[2] << ',' << yaw << ','
        << odom.x << ',' << odom.y << ',' << odom.heading << ','
        << sample.angles.left << ',' << sample.angles.right << ','
        << sample.speeds.left << ',' << sample.speeds.right << ','
        << applied.velocity.left << ',' << applied.velocity.right << ','
        << std::lround(sample.ground.red) << ',' << std::lround(sample.ground.green) << ','
        << std::lround(sample.ground.blue) << ',' << sample.ground.brightness() << ','
        << sample.distance << ',' << sample.gyro[0] << ',' << sample.gyro[1] << ',' << sample.gyro[2] << ','
        << sample.force << ',' << sample.armAngle << ','
        << sample.reflection << ',' << applied.lineError << ',' << applied.steering << ','
        << sample.acceleration[0] << ',' << sample.acceleration[1] << ',' << sample.acceleration[2] << '\n';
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
    etsim::WebotsSpikeRuntime runtime(robot, period, trace);
    const auto periodUs = static_cast<RELTIM>(period) * 1000;
    const auto geometry = readGeometry(robot);
    auto* const self = robot.getSelf();
    if (!self) {
        throw std::runtime_error("basic_drive requires a Supervisor robot");
    }
    const double maxSpeed = runtime.maxWheelSpeed();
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
        << "line_brightness_pct,line_error,line_steering_rad_s,hub_accel_x_m_s2,hub_accel_y_m_s2,hub_accel_z_m_s2\n";

    if (dly_tsk(periodUs) != E_OK) {
        return EXIT_SUCCESS;
    }
    etsim::SpikeRobot io;
    auto sample = io.read();
    etsim::Odometry odometry(geometry, sample.angles);
    etsim::DriveCommand applied{trace ? "trace_settle" : "settle", {0.0, 0.0}, true};
    std::string_view lastLoggedPhase;
    double nextConsoleTime = 0.0;
    do {
        odometry.update(sample.angles, dt);
        SYSTIM clockUs{};
        if (get_tim(&clockUs) != E_OK) {
            throw std::runtime_error("SPIKE-RT get_tim failed");
        }
        const double time = clockUs / 1000000.0;
        writeSample(csv, *self, time, applied, odometry.pose(), sample);
        if (trace && (time >= nextConsoleTime || lastLoggedPhase != applied.phase || applied.complete)) {
            writeTraceConsole(time, applied, sample.reflection, sample.speeds, geometry.radius);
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
            while (dly_tsk(periodUs) == E_OK) {
            }
            return status;
        }

        const auto next = trace ? lineTrace.update(time, dt, sample.ground, sample.reflection)
                                : maneuvers.update(time, odometry);
        if (next.brake != applied.brake || next.velocity.left != applied.velocity.left
            || next.velocity.right != applied.velocity.right) {
            io.apply(next);
        }
        applied = next;
        if (dly_tsk(periodUs) != E_OK) {
            break;
        }
        sample = io.read();
    } while (true);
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
