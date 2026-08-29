#pragma once

#include "StepScene.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Calculation/Target.hpp"
#include "../Calculation/BottleSampler.hpp"

namespace kait {

// ET相撲 手順4前半：ボトル探索シーンが記録した「発見時の走行体の角度」へ向けて
// 走行体の向きを合わせる（doc/sumo.md 手順3の「その後、記録した角度をもとに
// ボトル方向へ走行体の向きを合わせる」の実行部分）。
class TurnToBottleScene : public StepScene {
public:
    struct Config {
        double toleranceRad;
        int turnPower;
    };

    TurnToBottleScene(const BottleSampler& sampler, const Config& config,
                       const char* label = "Sumo4_TurnToBottle");

protected:
    void onSetup(RobotContext& ctx) override;
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    enum Outcome : StepOutcome {
        kHeadingReached = 1,
    };

    const BottleSampler& sampler_;
    Config config_;
    HeadingTarget target_;
    TurnToHeadingDriving driving_;
    HeadingJudgement guard_;
    Step step_;
};

}  // namespace kait
