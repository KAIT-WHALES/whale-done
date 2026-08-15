#include "LineJudgement.hpp"

namespace kait {

LineJudgement::LineJudgement(int32_t thresholdOverride)
    : thresholdOverride_(thresholdOverride) {}

bool LineJudgement::judge(RobotContext& ctx) {
    // 明示的な閾値指定がなければキャリブレーションの目標輝度を境界値として使う
    int32_t threshold = (thresholdOverride_ >= 0) ? thresholdOverride_ : ctx.calibration.targetBrightness;
    return ctx.device.colorSensor.getReflection() <= threshold;
}

}  // namespace kait
