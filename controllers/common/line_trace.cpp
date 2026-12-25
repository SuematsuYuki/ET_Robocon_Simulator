#include "line_trace.hpp"

#include <algorithm>
#include <cmath>

namespace etsim {
namespace {

// 停止したまま待つ時間と、エッジ検出・走行・制動の時間設定 [s]。
constexpr double settleTime = 0.18;
constexpr double seekTimeout = 3.0;
constexpr double runTimeout = 90.0;
constexpr double brakeTime = 0.40;
// 黒線と白地の境界で狙う輝度 [%]。PID は偏差から車体の旋回角速度 [rad/s] を求める。
constexpr double targetBrightness = 50.0;
constexpr double maxSteering = 2.1;

}  // namespace

double GroundColor::brightness() const {
    return 100.0 * (0.2126 * red + 0.7152 * green + 0.0722 * blue) / 255.0;
}

LineTrace::LineTrace(Geometry geometry, double maxWheelSpeed, LineTraceGains gains)
    : geometry_(geometry), maxWheelSpeed_(maxWheelSpeed), gains_(gains) {}

DriveCommand LineTrace::move(const char* phase, double speed, double steering, double error) const {
    // 車体の前進速度 [m/s] と旋回角速度 [rad/s] から左右輪の目標角速度 [rad/s] に換算する。
    const double change = geometry_.track * steering / 2.0;
    const double left = (speed - change) / geometry_.radius;
    const double right = (speed + change) / geometry_.radius;
    // 片輪が上限を超えた場合は、両輪を同じ比率で減速して旋回半径を保つ。
    const double scale = maxWheelSpeed_ / std::max({maxWheelSpeed_, std::abs(left), std::abs(right)});
    return {phase, {left * scale, right * scale}, false, false, error, steering * scale};
}

DriveCommand LineTrace::update(double time, double dt, GroundColor ground, double reflection) {
    if (time < settleTime) {
        return {"trace_settle", {0.0, 0.0}, true};
    }

    const double error = (targetBrightness - reflection) / 50.0;
    const bool blue = ground.blue - ground.red > 25.0 && ground.green - ground.red > 10.0;
    // 単発の色変化で停止しないように、青や白を連続で検知した時間を計測する。
    markerTime_ = blue ? markerTime_ + dt : 0.0;
    whiteTime_ = foundEdge_ && reflection > 75.0 && !blue ? whiteTime_ + dt : 0.0;

    if (!stopPhase_) {
        if (markerTime_ >= 0.024) {
            stopPhase_ = "trace_blue_stop";
        } else if ((!foundEdge_ && time > seekTimeout) || whiteTime_ > 1.20) {
            stopPhase_ = "trace_line_lost";
        } else if (time > runTimeout) {
            stopPhase_ = "trace_timeout";
        }
        if (stopPhase_) {
            brakeSince_ = time;
        }
    }
    if (stopPhase_) {
        return {stopPhase_, {0.0, 0.0}, true, time - brakeSince_ >= brakeTime, error, 0.0};
    }

    if (!foundEdge_) {
        // 車体は黒線の中央から出発する。まず低速で左に寄せ、白地との境界を見つける。
        if (reflection < 32.0) {
            return move("trace_seek", 0.10, 0.9, error);
        }
        foundEdge_ = true;
        previousError_ = error;
    }

    // センサー値の細かな変動で D 項が跳ねないよう、偏差の変化率を平滑化する。
    derivative_ += dt / (0.075 + dt) * ((error - previousError_) / dt - derivative_);
    previousError_ = error;
    const double candidate = std::clamp(integral_ + error * dt, -0.45, 0.45);
    const double unsaturated = gains_.kp * error + gains_.ki * candidate + gains_.kd * derivative_;
    // 旋回指令が上限を超えるとき、偏差を打ち消す方向に働く場合だけ積分を更新する。
    if (std::abs(unsaturated) < maxSteering || unsaturated * error < 0.0) {
        integral_ = candidate;
    }
    const double steering = std::clamp(gains_.kp * error + gains_.ki * integral_ + gains_.kd * derivative_,
                                       -maxSteering, maxSteering);
    // 旋回に必要な分を外輪の速度上限から引き、残りを前進速度に使う。
    // PIDが要求した旋回量を維持したまま、直線では両輪を速度上限まで使う。
    const double available = geometry_.radius * maxWheelSpeed_;
    const double speed = std::max(0.0, available - geometry_.track * std::abs(steering) / 2.0);
    return move("line_trace", speed, steering, error);
}

}  // namespace etsim
