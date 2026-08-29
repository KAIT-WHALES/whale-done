#include "SampleScenario.hpp"
#include "../Control/IScene.hpp"

namespace kait {

namespace {

/// 一定秒数が経過したら Done を返すスタブシーン
class StubScene : public IScene {
public:
    explicit StubScene(const char* label, double durationSec)
        : label_(label), durationSec_(durationSec), startSec_(0.0), started_(false) {}

    void onEnter(RobotContext& ctx) override {
        ctx.debug.activeScene = label_;
        started_ = false;
        fprintf(ctx.device.fp, "[SampleScenario] %s: onEnter\n", label_);
    }

    SceneStatus tick(RobotContext& ctx) override {
        if (!started_) {
            startSec_ = ctx.elapsedSec;
            started_ = true;
        }
        if (ctx.elapsedSec - startSec_ >= durationSec_) {
            return SceneStatus::Done;
        }
        return SceneStatus::Running;
    }

    void onExit(RobotContext& ctx) override {
        fprintf(ctx.device.fp, "[SampleScenario] %s: onExit (elapsed=%.2f)\n", label_, ctx.elapsedSec);
    }

    void reset() override { started_ = false; }

private:
    const char* label_;
    double durationSec_;
    double startSec_;
    bool started_;
};

}  // namespace

void SampleScenario::onEnter(RobotContext& ctx) {
    sceneRunner_.addScene(std::make_unique<StubScene>("Sample1", 1.0));
    sceneRunner_.addScene(std::make_unique<StubScene>("Sample2", 1.0));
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
