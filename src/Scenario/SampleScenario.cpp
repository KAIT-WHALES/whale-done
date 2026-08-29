#include "SampleScenario.hpp"
#include "../Control/IScene.hpp"
#include "../Calculation/utility.hpp"

namespace kait {

namespace {

/// 一定tick数が経過したら Done を返すスタブシーン
class StubScene : public IScene {
public:
    explicit StubScene(const char* label, int durationTicks)
        : label_(label), durationTicks_(durationTicks) {}

    void onEnter(RobotContext& ctx) override {
        ctx.debug.activeScene = label_;
        fprintf(ctx.device.fp, "[SampleScenario] %s: onEnter\n", label_);
    }

    SceneStatus tick(RobotContext& ctx) override {
        if (ctx.elapsedSec >= durationTicks_) {
            return SceneStatus::Done;
        }
        return SceneStatus::Running;
    }

    void onExit(RobotContext& ctx) override {
        fprintf(ctx.device.fp, "[SampleScenario] %s: onExit (elapsed=%.2f)\n", label_, ctx.elapsedSec);
    }

    void reset() override { }

private:
    const char* label_;
    int durationTicks_;
};

}  // namespace

void SampleScenario::onEnter(RobotContext& ctx) {
    sampleDetection_.reset();
    sampleCalculator_.reset();
    const BottleSearchSceneConfig searchConfig {
        /*maxScanAngleRad=*/utility::kPi,
        /*scanStepAngleRad=*/utility::kPi / 6.0,
        /*scanPauseSec=*/0.3,
        /*bottleDetectionThresholdMm=*/300,
        /*turnPower=*/20,
        /*headingToleranceRad=*/0.05,
        /*lineIgnoreMarginRad=*/utility::kPi / 18.0,
    };
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        sampleCalculator_, searchConfig, true));
    sceneRunner_.start(ctx);

    ctx.debug.activeScenario = "SampleScenario";
    fprintf(ctx.device.fp, "[SampleScenario] onEnter\n");
}

ScenarioStatus SampleScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void SampleScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[SampleScenario] onExit\n");
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void SampleScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
