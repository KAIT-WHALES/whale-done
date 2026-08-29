#pragma once
#include "IJudgement.hpp"
#include "../Calculation/BottleSampler.hpp"
#include <cstdint>

namespace kait {

// 「いま目の前にボトルがあるか」だけを見る判定クラス。
// BottleSampler::latestDistanceMm()（直近1回の計測値）と閾値を比較するだけの
// 副作用のない問い合わせ（以前はここで計測結果の「消費済みシーケンス」を管理していたが、
// 1周期に1回しか呼ばれない前提に統一したので不要になった）。
//
// 「探索でボトルを見つけられたか」（複数回計測の集約）は SearchResultJudgement が見る。
// 同じ距離センサでも見ているものの時間軸が違うため、意図的に別クラスにしている。
//
// この判定は接近区間（手順4）の「接近距離に到達したか」にも
// （閾値をapproachStopDistanceMmにして）流用する。
class BottleDetectionJudgement : public IJudgement {
public:
    BottleDetectionJudgement(const BottleSampler& sampler, int32_t thresholdMm);
    bool judge(RobotContext& ctx) override;

private:
    const BottleSampler& sampler_;
    int32_t thresholdMm_;
};

}  // namespace kait
