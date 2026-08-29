#pragma once

#include "StepScene.hpp"
#include "../Driving/lineTrace.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// ET相撲 手順1：右側のラインの「青マーカー」を起点に、指定距離だけライントレースする。
class LineTraceScene : public StepScene {
public:
    struct Config {
        double distanceMm;
        int power;
    };

    explicit LineTraceScene(const Config& config, const char* label = "Sumo1_LineTrace");

protected:
    void onSetup(RobotContext& ctx) override;
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    enum Outcome : StepOutcome {
        kDistanceReached = 1,
    };

    Config config_;
    LineTrace driving_;
    DistanceTarget distanceTarget_;
    DistanceJudgement distanceGuard_;
    Step step_;
};

}  // namespace kait
