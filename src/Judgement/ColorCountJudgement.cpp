#include "ColorCountJudgement.hpp"

namespace kait {

ColorCountJudgement::ColorCountJudgement(CourseColor targetColor,
                                         int targetCount,
                                         int requiredConsecutiveCount,
                                         int minGapConsecutiveCount)
    : targetColor_(targetColor),
      targetCount_(targetCount),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      minGapConsecutiveCount_(minGapConsecutiveCount),
      consecutiveCount_(0),
      gapCount_(0),
      count_(0),
      onMarker_(false) {}

bool ColorCountJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);
    const CourseColor detected =
        classifyHsv(hsv.h, hsv.s, hsv.v, ctx.calibration.colorThresholds);

    if (detected == targetColor_) {
        gapCount_ = 0;
        ++consecutiveCount_;
        // 連続検知が閾値に達した瞬間だけ1本として数える。
        // マーカーの上を走り続けている間は数えない。
        if (!onMarker_ && consecutiveCount_ >= requiredConsecutiveCount_) {
            onMarker_ = true;
            ++count_;
        }
    } else {
        consecutiveCount_ = 0;
        if (onMarker_) {
            // マーカーの上にいる間の超短い誤検知ですぐに「離れた」と
            // 判定しないよう、一定tick連続で見えなくなってから離れたとみなす
            ++gapCount_;
            if (gapCount_ >= minGapConsecutiveCount_) {
                onMarker_ = false;
                gapCount_ = 0;
            }
        }
    }

    return count_ >= targetCount_;
}

void ColorCountJudgement::reset() {
    consecutiveCount_ = 0;
    gapCount_ = 0;
    count_ = 0;
    onMarker_ = false;
}

void ColorCountJudgement::setTargetCount(int targetCount) {
    targetCount_ = targetCount;
}

}  // namespace kait
