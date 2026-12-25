#include "drive.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace etsim {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double timeout = 10.0;

enum class Motion { Brake, Straight, Turn };

struct Stage {
    const char* name;
    Motion motion;
    double target;  // Brake は秒、Straight は m、Turn は rad。負の距離は後退。
};

// 基本走行デモの順序と目標値。前進・後退・旋回の間に制動区間を挟む。
constexpr std::array stages{
    Stage{"settle", Motion::Brake, 0.40},
    Stage{"forward", Motion::Straight, 0.40},
    Stage{"brake_forward", Motion::Brake, 0.35},
    Stage{"reverse", Motion::Straight, -0.22},
    Stage{"brake_reverse", Motion::Brake, 0.35},
    Stage{"turn", Motion::Turn, pi / 2.0},
    Stage{"brake_turn", Motion::Brake, 0.50},
};

}  // namespace

Odometry::Odometry(Geometry geometry, Wheels initialAngles)
    : geometry_(geometry), previous_(initialAngles) {}

Wheels Odometry::update(Wheels angles, double dt) {
    const Wheels delta{angles.left - previous_.left, angles.right - previous_.right};
    previous_ = angles;
    // タイヤが滑らず転がると仮定し、左右の移動距離の平均と差から車体の移動量と旋回量を得る。
    const double distance = geometry_.radius * (delta.left + delta.right) / 2.0;
    const double turn = geometry_.radius * (delta.right - delta.left) / geometry_.track;
    // 1ステップの円弧を弦に換算し、旋回の中間角度を使って XY に投影する。
    const double halfTurn = turn / 2.0;
    const double chord = distance * (std::abs(halfTurn) < 1e-8 ? 1.0 : std::sin(halfTurn) / halfTurn);
    pose_.x += chord * std::cos(pose_.heading + halfTurn);
    pose_.y += chord * std::sin(pose_.heading + halfTurn);
    pose_.heading += turn;
    travel_ += distance;
    return {delta.left / dt, delta.right / dt};
}

BasicManeuvers::BasicManeuvers(Geometry geometry, double maxWheelSpeed)
    : geometry_(geometry), maxWheelSpeed_(maxWheelSpeed) {}

DriveCommand BasicManeuvers::update(double time, const Odometry& odometry) {
    while (stage_ < stages.size()) {
        const auto& stage = stages[stage_];
        const double elapsed = time - startTime_;
        if (stage.motion == Motion::Brake) {
            if (elapsed < stage.target) {
                return {stage.name, {0.0, 0.0}, true};
            }
        } else {
            const bool turning = stage.motion == Motion::Turn;
            const double progress = turning ? odometry.pose().heading - startHeading_
                                            : odometry.travel() - startTravel_;
            const double direction = std::copysign(1.0, stage.target);
            const double remaining = direction * (stage.target - progress);
            // その場旋回の残り角を、タイヤ中心が進む残り距離 [m] にそろえる。
            const double wheelDistance = turning ? remaining * geometry_.track / 2.0 : remaining;
            // 距離と角度をそれぞれの単位で判定し、トレッド変更で停止角の許容差が変わらないようにする。
            if (remaining > (turning ? 0.018 : 0.0015)) {
                if (elapsed >= timeout) {
                    throw std::runtime_error(std::string("maneuver timed out: ") + stage.name);
                }
                // 終点に近づくと減速する。速度上限はモーター仕様と区間ごとの両方を適用する。
                const double speed = direction * std::min({maxWheelSpeed_, turning ? 4.0 : 6.0,
                    std::max(0.8, 7.0 * wheelDistance / geometry_.radius)});
                return {stage.name, {turning ? -speed : speed, speed}, false};
            }
        }
        ++stage_;
        startTime_ = time;
        startTravel_ = odometry.travel();
        startHeading_ = odometry.pose().heading;
    }
    return {"complete", {0.0, 0.0}, true, true};
}

}  // namespace etsim
