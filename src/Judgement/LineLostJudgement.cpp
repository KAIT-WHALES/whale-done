#include "LineLostJudgement.hpp"

namespace kait {

LineLostJudgement::LineLostJudgement(int requiredConsecutiveCount)
    : requiredConsecutiveCount_(requiredConsecutiveCount),
      consecutiveCount_(0) {}

bool LineLostJudgement::judge(RobotContext& ctx) {
    const int32_t reflection = ctx.device.colorSensor.getReflection();
    if (reflection >= ctx.calibration.whiteBrightness) {
        ++consecutiveCount_;
    } else {
        consecutiveCount_ = 0;
    }
    return consecutiveCount_ >= requiredConsecutiveCount_;
}

void LineLostJudgement::reset() {
    consecutiveCount_ = 0;
}

}  // namespace kait
