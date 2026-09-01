#include "ColorJudgement.hpp"

namespace kait {

ColorJudgement::ColorJudgement(CourseColor targetColor,
                               int requiredConsecutiveCount,
                               const ColorThresholds& thresholds)
    : targetColor_(targetColor),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      thresholds_(thresholds),
      consecutiveCount_(0) {}

bool ColorJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);

    const CourseColor detected = classifyHsv(hsv.h, hsv.s, hsv.v, thresholds_);
    if (detected == targetColor_) {
        ++consecutiveCount_;
    } else {
        // 途切れたら数え直す
        consecutiveCount_ = 0;
    }

    return consecutiveCount_ >= requiredConsecutiveCount_;
}

void ColorJudgement::reset() {
    consecutiveCount_ = 0;
}

}  // namespace kait
