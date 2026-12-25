#pragma once

#include <cstddef>

namespace etsim {

struct Geometry {
    double radius;  // タイヤ半径 [m]
    double track;   // 左右タイヤの中心間距離 [m]
};

struct Wheels {
    double left;
    double right;
};

struct Pose {
    // 走行開始時の位置・向きを原点とする。位置は [m]、正の角度は左旋回 [rad]。
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
};

class Odometry {
public:
    Odometry(Geometry geometry, Wheels initialAngles);
    // 左右の累積エンコーダー角 [rad] と前回からの時間 [s] で姿勢を更新し、各輪の速度 [rad/s] を返す。
    Wheels update(Wheels angles, double dt);
    const Pose& pose() const { return pose_; }
    double travel() const { return travel_; }

private:
    Geometry geometry_;
    Wheels previous_;
    Pose pose_;
    double travel_ = 0.0;
};

struct DriveCommand {
    const char* phase;
    Wheels velocity;  // Webots の左右モーターに渡す目標角速度 [rad/s]
    bool brake;
    bool complete = false;
    double lineError = 0.0;  // ライントレースの正規化した輝度偏差
    double steering = 0.0;   // 車体の旋回角速度指令 [rad/s]
};

class BasicManeuvers {
public:
    BasicManeuvers(Geometry geometry, double maxWheelSpeed);
    DriveCommand update(double time, const Odometry& odometry);

private:
    Geometry geometry_;
    double maxWheelSpeed_;
    std::size_t stage_ = 0;
    double startTime_ = 0.0;
    double startTravel_ = 0.0;
    double startHeading_ = 0.0;
};

}  // namespace etsim
