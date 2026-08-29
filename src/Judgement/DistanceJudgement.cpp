#include "DistanceJudgement.hpp"
#include <cmath>

namespace kait {

DistanceJudgement::DistanceJudgement(const DistanceTarget& target)
    : target_(target), startTravelledMm_(0.0), initialized_(false) {}

bool DistanceJudgement::judge(RobotContext& ctx) {
    if (!initialized_) {
        // 初回呼び出し時に基準点（積算走行距離）を記録する
        startTravelledMm_ = ctx.odometry.travelledMm();
        initialized_ = true;
        return false;
    }

    double travelled = ctx.odometry.travelledMm() - startTravelledMm_;
    return travelled >= target_.distanceMm;
}

void DistanceJudgement::reset() {
    initialized_ = false;
    startTravelledMm_ = 0.0;
}

}  // namespace kait
