#pragma once
#include "IJudgement.hpp"
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// 目標の色を「N回目に検知したか」を判定するクラス。
// 通過するたびに数え、指定回数に達したらtrueを返す。
//
// ColorJudgement が「その色を見つけたか」だけを見るのに対し、
// こちらは本数を数える。ボトルデリバリーで
// 「黄なら2本目、青なら3本目、赤なら4本目の青線で曲がる」を表すために使う。
//
// マーカーの上を走っている間は毎tick検知し続けるので、
// 「色から外れて再び検知した」ときだけ1本として数える（立ち上がり検出）。
//
// マーカーの上にいる間、ノイズで単発〜数tickだけ検知が途切れることがある。
// 途切れた瞬間に「マーカーから離れた」と扱うと、同じマーカーを渡っている
// 最中にもう1本として数えてしまう。そのため、離れたと確定させるのも
// 一定tick連続で見えなくなってからにする（超短い時間の誤検知はまとめて1本にする）。
class ColorCountJudgement : public IJudgement {
public:
    // しきい値はキャリブレーションの実測値（ctx.calibration.colorThresholds）を使う。
    // minGapConsecutiveCount: マーカーから離れたと確定するまでに必要な、
    // 目標色が見えない連続tick数（既定10tick、8ms×10＝80ms）。
    explicit ColorCountJudgement(CourseColor targetColor,
                                 int targetCount,
                                 int requiredConsecutiveCount = 3,
                                 int minGapConsecutiveCount = 10);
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
    int minGapConsecutiveCount_;

    int consecutiveCount_;  // 連続して目標色を見ているtick数
    int gapCount_;          // マーカーの上にいる間、連続して目標色を見ていないtick数
    int count_;             // 数えた本数
    bool onMarker_;         // いま1本のマーカーの上にいるか（二重カウント防止）
};

}  // namespace kait
