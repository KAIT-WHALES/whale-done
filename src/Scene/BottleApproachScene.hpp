#pragma once

#include "StepScene.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Judgement/BottleDetectionJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Calculation/Target.hpp"
#include "../Calculation/BottleSampler.hpp"

namespace kait {

// ET相撲 手順4後半：向きを合わせた後、ボトルへ向かって直線的に走行する。
// 主終了条件は距離センサの実測値が指定接近距離に到達したこと（BottleDetectionJudgementを
// approachStopDistanceMmで流用する）。ソナーが安定しない場合の保険として、
// 積算走行距離がapproachMaxDistanceMmに達したら強制終了する（優先度は保険の方を低くする）。
class BottleApproachScene : public StepScene {
public:
    struct Config {
        int power;
        int32_t approachStopDistanceMm;
        double approachMaxDistanceMm;
    };

    BottleApproachScene(BottleSampler& sampler, const Config& config,
                         const char* label = "Sumo4_BottleApproach");

protected:
    void onSetup(RobotContext& ctx) override;
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    enum Outcome : StepOutcome {
        kBottleReached = 1,
        kMaxDistanceReached = 2,
    };

    BottleSampler& sampler_;
    Config config_;
    StraightDriving driving_;
    BottleDetectionJudgement stopGuard_;
    DistanceTarget maxDistanceTarget_;
    DistanceJudgement maxDistanceGuard_;
    Step step_;
};

}  // namespace kait
