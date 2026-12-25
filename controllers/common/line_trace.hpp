#pragma once

#include "drive.hpp"

namespace etsim {

struct GroundColor {
    // 下向きセンサーの RGB。各成分は 0〜255 で、複数画素を平均した値も扱う。
    double red;
    double green;
    double blue;

    double brightness() const;  // RGB から求めた 0〜100% の輝度
};

struct LineTraceGains {
    double kp = 2.25;
    double ki = 0.45;
    double kd = 0.035;
};

// 下向きセンサーで黒線の左縁を追従し、青マーカーを検出したら制動する。
class LineTrace {
public:
    LineTrace(Geometry geometry, double maxWheelSpeed, LineTraceGains gains = {});
    // シミュレーション時刻 [s] と前回からの時間 [s] を受け取り、左右輪の指令を返す。
    DriveCommand update(double time, double dt, GroundColor ground, double reflection);

private:
    DriveCommand move(const char* phase, double speed, double steering, double error) const;

    Geometry geometry_;
    double maxWheelSpeed_;
    LineTraceGains gains_;
    bool foundEdge_ = false;
    double previousError_ = 0.0;
    double integral_ = 0.0;
    double derivative_ = 0.0;
    double markerTime_ = 0.0;
    double whiteTime_ = 0.0;
    double brakeSince_ = 0.0;
    const char* stopPhase_ = nullptr;
};

}  // namespace etsim
