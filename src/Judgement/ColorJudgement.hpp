#pragma once
#include "IJudgement.hpp"
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// カラーセンサが目標の色を検知したかを判定するクラス。
// 単発のノイズで成立しないよう、連続して規定回数検知したときにtrueを返す。
// コース上の色マーカー（右ラインの青・赤・黄・緑）を起点にするときに使う。
class ColorJudgement : public IJudgement {
public:
    // しきい値はキャリブレーションの実測値（ctx.calibration.colorThresholds）を使う。
    // label を渡すと、実際に読んでいる色が変わるたびにBluetoothへ出す
    // （毎tick出すとログが溢れるため）。狙った色を検知できているかを
    // 実機で切り分けたい場所（シナリオの境目など）だけに付ける想定。
    // 既定のnullptrではログを出さない。
    explicit ColorJudgement(CourseColor targetColor,
                            int requiredConsecutiveCount = 3,
                            const char* label = nullptr);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    CourseColor targetColor_;
    int requiredConsecutiveCount_;
    int consecutiveCount_;
    const char* label_;
    CourseColor lastLogged_;
    bool haveLastLogged_;
};

}  // namespace kait
