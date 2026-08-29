#pragma once
#include "IJudgement.hpp"
#include "LineJudgement.hpp"

namespace kait {

// ET相撲 手順3の終了条件A（黒線検知、最優先）。
//
// 探索開始直後は右ラインの近くにいるため、探索開始からの累積回転量が
// minArmRotationRad を超えるまでは黒線検知を無視する（開始ラインの誤検知対策）。
// また、最大旋回角付近（lineIgnoreMarginRad以内）の黒線検知もチャタリング対策で無視し、
// 「最大旋回角に到達（未発見）」の判定を優先させる。
//
// 累積回転量は自分では持たず、呼び出し側（Scene）が探索開始時に一度だけ捕まえた
// 基準点への参照(scanStartRotationRad)を受け取る。基準点は探索中ずっと不変なので、
// このクラス自体は内部状態を持たない（Turning/Pausing両方のStepで安全に使い回せる）。
class LineAbortJudgement : public IJudgement {
public:
    LineAbortJudgement(const double& scanStartRotationRad, double minArmRotationRad,
                       double maxScanAngleRad, double lineIgnoreMarginRad);
    bool judge(RobotContext& ctx) override;

private:
    const double& scanStartRotationRad_;
    double minArmRotationRad_;
    double maxScanAngleRad_;
    double lineIgnoreMarginRad_;
    LineJudgement lineJudgement_;
};

}  // namespace kait
