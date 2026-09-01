#pragma once
#include "IJudgement.hpp"
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// カラーセンサが目標の色を検知したかを判定するクラス。
// 単発のノイズで成立しないよう、連続して規定回数検知したときにtrueを返す。
// コース上の色マーカー（右ラインの青・赤・黄・緑）を起点にするときに使う。
class ColorJudgement : public IJudgement {
public:
    explicit ColorJudgement(CourseColor targetColor,
                            int requiredConsecutiveCount = 3,
                            const ColorThresholds& thresholds = ColorThresholds{});
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    CourseColor targetColor_;
    int requiredConsecutiveCount_;
    ColorThresholds thresholds_;
    int consecutiveCount_;
};

}  // namespace kait
