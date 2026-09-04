#include "ColorJudgement.hpp"
#include <cstdio>

namespace kait {

ColorJudgement::ColorJudgement(CourseColor targetColor,
                               int requiredConsecutiveCount,
                               const char* label)
    : targetColor_(targetColor),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      consecutiveCount_(0),
      label_(label),
      lastLogged_(CourseColor::Unknown),
      haveLastLogged_(false) {}

bool ColorJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);

    const CourseColor detected =
        classifyHsv(hsv.h, hsv.s, hsv.v, ctx.calibration.colorThresholds);

    if (label_ != nullptr && (!haveLastLogged_ || detected != lastLogged_)) {
        fprintf(ctx.device.fp, "[%s] 読み取り中の色: %s (待っている色: %s)\n",
                label_, toColorName(detected), toColorName(targetColor_));
        lastLogged_ = detected;
        haveLastLogged_ = true;
    }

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
    haveLastLogged_ = false;
}

}  // namespace kait
