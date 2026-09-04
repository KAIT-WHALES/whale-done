#include "NotColorJudgement.hpp"

namespace kait {

NotColorJudgement::NotColorJudgement(CourseColor excludedColor,
                                     int requiredConsecutiveCount)
    : excludedColor_(excludedColor),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      consecutiveCount_(0) {}

bool NotColorJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);

    const CourseColor detected =
        classifyHsv(hsv.h, hsv.s, hsv.v, ctx.calibration.colorThresholds);
    if (detected != excludedColor_) {
        ++consecutiveCount_;
    } else {
        // 除外色を再び見たら数え直す
        consecutiveCount_ = 0;
    }

    return consecutiveCount_ >= requiredConsecutiveCount_;
}

void NotColorJudgement::reset() {
    consecutiveCount_ = 0;
}

}  // namespace kait
