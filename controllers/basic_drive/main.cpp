#include "drive.hpp"
#include "line_trace.hpp"

#include "spike_robot.hpp"
#include "webots_runtime.hpp"

#include <kernel.h>
#undef alignof  // ASP3 の GCC 用マクロから C++17 のキーワードを戻す。
#include <webots/Emitter.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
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

struct RobotConfig {
    etsim::Geometry geometry;
    bool sensorSpecifications = false;
};

double trialParameter(const char* name, double fallback) {
    const char* text = std::getenv(name);
    if (!text) return fallback;
    std::istringstream input(text);
    input.imbue(std::locale::classic());
    double value;
    if (!(input >> value) || !std::isfinite(value) || value < 0.0 || !(input >> std::ws).eof()) {
        throw std::runtime_error(std::string("invalid trial parameter ") + name);
    }
    return value;
}

RobotConfig readRobotConfig(const webots::Robot& robot) {
    std::istringstream config(robot.getCustomData());
    config.imbue(std::locale::classic());
    etsim::Geometry geometry{};
    if (!(config >> geometry.radius >> geometry.track) || !std::isfinite(geometry.radius)
        || !std::isfinite(geometry.track) || geometry.radius <= 0.0 || geometry.track <= 0.0) {
        throw std::runtime_error("invalid wheel radius or track width in Robot.customData");
    }
    int specifications = 0;
    config >> specifications;
    return {geometry, specifications == 1};
}

void writeSample(std::ostream& csv, const webots::Node& robot, double time,
                 const etsim::DriveCommand& applied, const etsim::Pose& odom,
                 const etsim::SpikeReadings& sample, const etsim::RawSensorReadings& raw) {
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
        << sample.acceleration[0] << ',' << sample.acceleration[1] << ',' << sample.acceleration[2] << ','
        << sample.touched << ',' << raw.peripheralTime << ',' << raw.imuTime << ','
        << raw.rgb[0] << ',' << raw.rgb[1] << ',' << raw.rgb[2] << ',' << raw.distance << ',' << raw.force << ','
        << raw.gyro[0] << ',' << raw.gyro[1] << ',' << raw.gyro[2] << ','
        << raw.acceleration[0] << ',' << raw.acceleration[1] << ',' << raw.acceleration[2] << ','
        << raw.leftEncoder << ',' << raw.rightEncoder << '\n';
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

int run(webots::Supervisor& robot, bool quit, bool trace, webots::Emitter* trialStatus) {
    const int period = static_cast<int>(robot.getBasicTimeStep());
    const auto config = readRobotConfig(robot);
    const bool specifications = config.sensorSpecifications;
    const auto geometry = config.geometry;
    const int controlMs = specifications ? etsim::sensorParameters.controlPeriodMs : period;
    const double dt = controlMs / 1000.0;
    etsim::SensorTrial sensorTrial;
    etsim::LineTraceGains gains;
    if (trialStatus) {
        gains.kp = trialParameter("ET_TRIAL_KP", gains.kp);
        gains.ki = trialParameter("ET_TRIAL_KI", gains.ki);
        gains.kd = trialParameter("ET_TRIAL_KD", gains.kd);
        const double seed = trialParameter("ET_TRIAL_SEED", sensorTrial.seed);
        if (seed > 4294967295.0 || seed != std::floor(seed)) {
            throw std::runtime_error("invalid ET_TRIAL_SEED");
        }
        sensorTrial.seed = static_cast<uint32_t>(seed);
        sensorTrial.colorNoisePct = trialParameter("ET_TRIAL_COLOR_NOISE", 0.0);
    }
    etsim::WebotsSpikeRuntime runtime(robot, period, trace, specifications, sensorTrial);
    const auto periodUs = static_cast<RELTIM>(controlMs) * 1000;
    auto* const self = robot.getSelf();
    if (!self) {
        throw std::runtime_error("basic_drive requires a Supervisor robot");
    }
    const double maxSpeed = runtime.maxWheelSpeed();
    etsim::BasicManeuvers maneuvers(geometry, maxSpeed);
    etsim::LineTrace lineTrace(geometry, maxSpeed, gains);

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
        << "line_brightness_pct,line_error,line_steering_rad_s,hub_accel_x_m_s2,hub_accel_y_m_s2,hub_accel_z_m_s2,"
        << "side_touched,peripheral_sample_time_s,imu_sample_time_s,raw_ground_r,raw_ground_g,raw_ground_b,"
        << "raw_front_distance_m,raw_side_force_n,raw_hub_gyro_x_rad_s,raw_hub_gyro_y_rad_s,raw_hub_gyro_z_rad_s,"
        << "raw_hub_accel_x_m_s2,raw_hub_accel_y_m_s2,raw_hub_accel_z_m_s2,"
        << "raw_left_encoder_rad,raw_right_encoder_rad\n";

    const int warmupMs = specifications ? std::max(controlMs, etsim::sensorParameters.peripheralPeriodMs) : period;
    if (dly_tsk(static_cast<RELTIM>(warmupMs) * 1000) != E_OK) {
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
        writeSample(csv, *self, time, applied, odometry.pose(), sample, runtime.rawReadings());
        if (trace && (time >= nextConsoleTime || lastLoggedPhase != applied.phase || applied.complete)) {
            writeTraceConsole(time, applied, sample.reflection, sample.speeds, geometry.radius);
            if (trialStatus) csv.flush();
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
            std::cout << (overrideLog ? logPath : std::filesystem::absolute(logPath)) << std::endl;
            if (trialStatus) {
                trialStatus->send(applied.phase, static_cast<int>(std::strlen(applied.phase) + 1));
            } else if (quit) {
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
    const bool testing = std::getenv("ET_SIM_TRIAL") != nullptr;
    auto* trialStatus = testing ? robot.getEmitter("trial status") : nullptr;
    try {
        if (testing && !trialStatus) throw std::runtime_error("missing trial status emitter");
        return run(robot, quit && std::string(quit) == "1", trace && std::string(trace) == "1", trialStatus);
    } catch (const std::exception& error) {
        std::cerr << "basic_drive: " << error.what() << std::endl;
        if (trialStatus) {
            constexpr char status[] = "controller_error";
            trialStatus->send(status, sizeof(status));
        } else {
            robot.simulationQuit(EXIT_FAILURE);
        }
        robot.step(static_cast<int>(robot.getBasicTimeStep()));
        return EXIT_FAILURE;
    }
}
