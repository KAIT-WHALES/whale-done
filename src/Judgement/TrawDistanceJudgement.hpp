#pragma once
#include "IJudgement.hpp"

namespace kait {

// 超音波センサの TRAW（生の往復エコー時間から求めた距離）だけを見る判定。
// DISTL（getDistance）は弱いエコーを無効値に落とすため、曲面の力士ボトルを
// 見失うことがある（src/Device/UltrasonicSensor.hpp 参照）。
// そのためこの判定は TRAW だけを使い、DISTL とは混ぜない
// （モードを混在させると切替に毎回50msかかり制御周期に間に合わなくなる）。
//
// ノイズで単発の誤検知を拾わないよう、連続で条件を満たした回数を数える。
class TrawDistanceJudgement : public IJudgement {
public:
    explicit TrawDistanceJudgement(double thresholdMm, int requiredConsecutive = 1);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    double thresholdMm_;
    int requiredConsecutive_;
    int consecutive_;
};

}  // namespace kait
