#include "NotColorJudgement.hpp"
#include <cstdio>

namespace kait {

NotColorJudgement::NotColorJudgement(CourseColor excludedColor,
                                     int requiredConsecutiveCount,
                                     const char* label)
    : excludedColor_(excludedColor),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      consecutiveCount_(0),
      label_(label),
      lastLogged_(CourseColor::Unknown),
      haveLastLogged_(false) {}

bool NotColorJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);

    const CourseColor detected =
        classifyHsv(hsv.h, hsv.s, hsv.v, ctx.calibration.colorThresholds);

    if (label_ != nullptr && (!haveLastLogged_ || detected != lastLogged_)) {
        fprintf(ctx.device.fp, "[%s] 読み取り中の色: %s (%s でなくなるのを待っている)\n",
                label_, toColorName(detected), toColorName(excludedColor_));
        lastLogged_ = detected;
        haveLastLogged_ = true;
    }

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
    haveLastLogged_ = false;
}

}  // namespace kait
