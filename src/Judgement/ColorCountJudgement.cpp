#include "ColorCountJudgement.hpp"

namespace kait {

ColorCountJudgement::ColorCountJudgement(CourseColor targetColor,
                                         int targetCount,
                                         int requiredConsecutiveCount,
                                         const ColorThresholds& thresholds)
    : targetColor_(targetColor),
      targetCount_(targetCount),
      requiredConsecutiveCount_(requiredConsecutiveCount),
      thresholds_(thresholds),
      consecutiveCount_(0),
      count_(0),
      onMarker_(false) {}

bool ColorCountJudgement::judge(RobotContext& ctx) {
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);
    const CourseColor detected = classifyHsv(hsv.h, hsv.s, hsv.v, thresholds_);

    if (detected == targetColor_) {
        ++consecutiveCount_;
        // 連続検知が閾値に達した瞬間だけ1本として数える。
        // マーカーの上を走り続けている間は数えない。
        if (!onMarker_ && consecutiveCount_ >= requiredConsecutiveCount_) {
            onMarker_ = true;
            ++count_;
        }
    } else {
        consecutiveCount_ = 0;
        // マーカーから外れたので、次の検知を新しい1本として数えられるようにする
        onMarker_ = false;
    }

    return count_ >= targetCount_;
}

void ColorCountJudgement::reset() {
    consecutiveCount_ = 0;
    count_ = 0;
    onMarker_ = false;
}

void ColorCountJudgement::setTargetCount(int targetCount) {
    targetCount_ = targetCount;
}

}  // namespace kait
