#pragma once
#include "IJudgement.hpp"
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// 目標の色を「N回目に検知したか」を判定するクラス。
// 通過するたびに数え、指定回数に達したらtrueを返す。
//
// ColorJudgement が「その色を見つけたか」だけを見るのに対し、
// こちらは本数を数える。ボトルデリバリーで
// 「赤なら2本目、青なら3本目、黄なら4本目の青線で曲がる」を表すために使う。
//
// マーカーの上を走っている間は毎tick検知し続けるので、
// 「色から外れて再び検知した」ときだけ1本として数える（立ち上がり検出）。
class ColorCountJudgement : public IJudgement {
public:
    explicit ColorCountJudgement(CourseColor targetColor,
                                 int targetCount,
                                 int requiredConsecutiveCount = 3,
                                 const ColorThresholds& thresholds = ColorThresholds{});
    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 目標本数を動的に変更する（読み取ったボトルの色から決める場合など）
    void setTargetCount(int targetCount);

    // これまでに数えた本数
    int count() const { return count_; }

private:
    CourseColor targetColor_;
    int targetCount_;
    int requiredConsecutiveCount_;
    ColorThresholds thresholds_;

    int consecutiveCount_;  // 連続して目標色を見ているtick数
    int count_;             // 数えた本数
    bool onMarker_;         // いま1本のマーカーの上にいるか（二重カウント防止）
};

}  // namespace kait
