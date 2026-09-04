#include "TrawDistanceJudgement.hpp"

namespace kait {

TrawDistanceJudgement::TrawDistanceJudgement(double thresholdMm, int requiredConsecutive)
    : thresholdMm_(thresholdMm),
      requiredConsecutive_(requiredConsecutive),
      consecutive_(0) {}

bool TrawDistanceJudgement::judge(RobotContext& ctx) {
    const double traw = ctx.device.ultrasonicSensor.getRawDistance();
    const bool within = (traw >= 0.0) && (traw <= thresholdMm_);
    consecutive_ = within ? consecutive_ + 1 : 0;
    return consecutive_ >= requiredConsecutive_;
}

void TrawDistanceJudgement::reset() {
    consecutive_ = 0;
}

}  // namespace kait
