#include "DistanceJudgement.hpp"
#include <cmath>

namespace kait {

DistanceJudgement::DistanceJudgement(double targetDistanceMm)
    : targetDistanceMm_(targetDistanceMm),
      startLeftEncoder_(0),
      startRightEncoder_(0),
      initialized_(false) {}

bool DistanceJudgement::judge(RobotContext& ctx) {
    if (!initialized_) {
        // 初回呼び出し時に開始エンコーダ値を記録する
        startLeftEncoder_ = ctx.device.motor.getLeftEncoder();
        startRightEncoder_ = ctx.device.motor.getRightEncoder();
        initialized_ = true;
        return false;
    }

    // 左右エンコーダの平均移動距離を計算する
    double leftDist = std::abs(
        (ctx.device.motor.getLeftEncoder() - startLeftEncoder_) * kMmPerCount);
    double rightDist = std::abs(
        (ctx.device.motor.getRightEncoder() - startRightEncoder_) * kMmPerCount);
    double avgDist = (leftDist + rightDist) / 2.0;

    return avgDist >= targetDistanceMm_;
}

void DistanceJudgement::reset() {
    initialized_ = false;
    startLeftEncoder_ = 0;
    startRightEncoder_ = 0;
}

void DistanceJudgement::setTargetDistance(double targetDistanceMm) {
    targetDistanceMm_ = targetDistanceMm;
}

}  // namespace kait
