#pragma once
#include "IJudgement.hpp"
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// カラーセンサが目標の色を検知したかを判定するクラス。
// 単発のノイズで成立しないよう、連続して規定回数検知したときにtrueを返す。
// コース上の色マーカー（右ラインの青・赤・黄・緑）を起点にするときに使う。
//
// マーカーに差し掛かる途中、ノイズで単発〜数tickだけ目標色を見失うことがある。
// 見失うたびに数え直すと、そのチャタリングのせいで規定回数に
// なかなか達せず、検知が遅れたり不安定になったりする。そのため、
// 数え直すのも一定tick連続（既定10tick）で見えなくなってからにする
// （超短い時間の途切れはまとめて無視する）。
class ColorJudgement : public IJudgement {
public:
    // 既定値の8ms×10tick=80ms。SumoScenarioなどで minGapConsecutiveCount
    // だけ明示指定したい呼び出し側が、既定値を再掲せず参照できるようにしてある。
    static constexpr int kDefaultMinGapConsecutiveCount = 10;

    // しきい値は既定では ctx.calibration.colorThresholds を使うが、
    // thresholdsOverride を渡すとそちらを優先して使う。
    // お団子の青丸のように、通常の青線とは別のHSV窓で判定したい場所
    // （ColorClassifier.hpp の kDangoColorThresholds 等）で使う。
    // ポインタは judge() を呼ぶあいだ有効な、寿命の長いオブジェクトを渡すこと。
    //
    // label を渡すと、実際に読んでいる色が変わるたびにBluetoothへ出す
    // （毎tick出すとログが溢れるため）。狙った色を検知できているかを
    // 実機で切り分けたい場所（シナリオの境目など）だけに付ける想定。
    // 既定のnullptrではログを出さない。
    // minGapConsecutiveCount: 連続検知を数え直すまでに必要な、
    // 目標色が見えない連続tick数（既定10tick、8ms×10＝80ms）。
    explicit ColorJudgement(CourseColor targetColor,
                            int requiredConsecutiveCount = 3,
                            const char* label = nullptr,
                            int minGapConsecutiveCount = kDefaultMinGapConsecutiveCount,
                            const ColorThresholds* thresholdsOverride = nullptr);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    CourseColor targetColor_;
    int requiredConsecutiveCount_;
    int minGapConsecutiveCount_;
    const ColorThresholds* thresholdsOverride_;
    int consecutiveCount_;
    int gapCount_;  // 検知が続いている最中に、連続して目標色を見ていないtick数
    const char* label_;
    CourseColor lastLogged_;
    bool haveLastLogged_;
};

}  // namespace kait
