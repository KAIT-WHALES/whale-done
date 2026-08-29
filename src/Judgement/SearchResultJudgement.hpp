#pragma once
#include "IJudgement.hpp"
#include "../Calculation/BottleSampler.hpp"

namespace kait {

// 「この停止区間で、ボトルを見つけたと言えるだけのサンプルが集まったか」を見る判定クラス。
// BottleSampler::hitCount()（サンプル窓のうち閾値以内だった件数）を必要検知件数と
// 比較するだけの、副作用のない問い合わせ。
//
// BottleDetectionJudgement（いま目の前にあるか、1回の計測）とは見ているものの
// 時間軸が違うので意図的に分けている
// （力士ボトルの反射特性で1回の計測を取りこぼしても、複数回計測の多数決で拾う）。
class SearchResultJudgement : public IJudgement {
public:
    SearchResultJudgement(const BottleSampler& sampler, int requiredHits);
    bool judge(RobotContext& ctx) override;

private:
    const BottleSampler& sampler_;
    int requiredHits_;
};

}  // namespace kait
