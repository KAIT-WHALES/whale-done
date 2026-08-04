#include <memory>
#include <cstdio>

#include "SampleScenario.hpp"
#include "IScene.hpp"
#include "../Context.hpp"

namespace kait {

namespace {

/// 一定tick数が経過したら Done を返すスタブシーン
class StubScene : public IScene {
public:
    explicit StubScene(const char* label, int durationTicks)
        : label_(label), durationTicks_(durationTicks) {}

    void onEnter(RobotContext& ctx) override {
        ctx.activeScene = label_;
        fprintf(ctx.fp, "[SampleScenario] %s: onEnter\n", label_);
    }

    SceneStatus tick(RobotContext& ctx) override {
        if (ctx.elapsedSec >= durationTicks_) {
            return SceneStatus::Done;
        }
        return SceneStatus::Running;
    }

    void onExit(RobotContext& ctx) override {
        fprintf(ctx.fp, "[SampleScenario] %s: onExit (elapsed=%.2f)\n", label_, ctx.elapsedSec);
    }

    void reset() override { }

private:
    const char* label_;
    int durationTicks_;
};

}  // namespace

void SampleScenario::onEnter(RobotContext& ctx) {
    // SceneA(50tick) → SceneB(30tick) を順に実行
    sceneRunner_.clear();
    sceneRunner_.addScene(std::make_unique<StubScene>("SceneA", 50));
    sceneRunner_.addScene(std::make_unique<StubScene>("SceneB", 30));
    sceneRunner_.start(ctx);

    ctx.activeScenario = "SampleScenario";
    fprintf(ctx.fp, "[SampleScenario] onEnter\n");
}

ScenarioStatus SampleScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void SampleScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.fp, "[SampleScenario] onExit\n");
    ctx.activeScenario.clear();
    ctx.activeScene.clear();
}

void SampleScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
