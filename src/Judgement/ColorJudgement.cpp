#include "ColorJudgement.hpp"
#include <cstdio>

namespace kait {

ColorJudgement::ColorJudgement(CourseColor targetColor,
                               int requiredConsecutiveCount,
                               const char* label,
                               int minGapConsecutiveCount,
                               const ColorThresholds* thresholdsOverride)
    : targetColor_(targetColor),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      minGapConsecutiveCount_(minGapConsecutiveCount),
      thresholdsOverride_(thresholdsOverride),
      consecutiveCount_(0),
      gapCount_(0),
      label_(label),
      lastLogged_(CourseColor::Unknown),
      haveLastLogged_(false) {}

bool ColorJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);

    const ColorThresholds& thresholds =
        thresholdsOverride_ != nullptr ? *thresholdsOverride_ : ctx.calibration.colorThresholds;
    const CourseColor detected = classifyHsv(hsv.h, hsv.s, hsv.v, thresholds);

    if (label_ != nullptr && (!haveLastLogged_ || detected != lastLogged_)) {
        fprintf(ctx.device.fp, "[%s] 読み取り中の色: %s (待っている色: %s)\n",
                label_, toColorName(detected), toColorName(targetColor_));
        lastLogged_ = detected;
        haveLastLogged_ = true;
    }

    if (detected == targetColor_) {
        gapCount_ = 0;
        ++consecutiveCount_;
    } else if (consecutiveCount_ > 0) {
        // マーカーに差し掛かっている最中の超短い途切れですぐに数え直さないよう、
        // 一定tick連続で見えなくなってから途切れたとみなす
        ++gapCount_;
        if (gapCount_ >= minGapConsecutiveCount_) {
            consecutiveCount_ = 0;
            gapCount_ = 0;
        }
    }

    return consecutiveCount_ >= requiredConsecutiveCount_;
}

void ColorJudgement::reset() {
    consecutiveCount_ = 0;
    gapCount_ = 0;
    haveLastLogged_ = false;
}

}  // namespace kait
