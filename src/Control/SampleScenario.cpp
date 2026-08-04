#include "scenario/SampleScene.hpp"
#include "scenario/IPhase.hpp"
#include "Context.hpp"

#include <memory>
#include <cstdio>

namespace kait {

namespace {

/// 一定tick数が経過したら Done を返すスタブフェーズ
class StubPhase : public IPhase {
public:
    explicit StubPhase(const char* label, int durationTicks)
        : label_(label), durationTicks_(durationTicks) {}

    void onEnter(RobotContext& ctx) override {
        tickCount_ = 0;
        ctx.activePhase = label_;
        fprintf(ctx.fp, "[SampleScene] %s: onEnter\n", label_);
    }

    PhaseStatus tick(RobotContext&) override {
        ++tickCount_;
        if (tickCount_ >= durationTicks_) {
            return PhaseStatus::Done;
        }
        return PhaseStatus::Running;
    }

    void onExit(RobotContext& ctx) override {
        fprintf(ctx.fp, "[SampleScene] %s: onExit (ticks=%d)\n", label_, tickCount_);
    }

    void reset() override {
        tickCount_ = 0;
    }

private:
    const char* label_;
    int durationTicks_;
    int tickCount_ {0};
};

}  // namespace

void SampleScene::onEnter(RobotContext& ctx) {
    // PhaseA(50tick) → PhaseB(30tick) を順に実行
    phaseRunner_.clear();
    phaseRunner_.addPhase(std::make_unique<StubPhase>("PhaseA", 50));
    phaseRunner_.addPhase(std::make_unique<StubPhase>("PhaseB", 30));
    phaseRunner_.start(ctx);

    ctx.activeScene = "SampleScene";
    fprintf(ctx.fp, "[SampleScene] onEnter\n");
}

SceneStatus SampleScene::tick(RobotContext& ctx) {
    phaseRunner_.tick(ctx);

    if (phaseRunner_.finished()) {
        return SceneStatus::Success;
    }
    return SceneStatus::Running;
}

void SampleScene::onExit(RobotContext& ctx) {
    fprintf(ctx.fp, "[SampleScene] onExit\n");
    ctx.activeScene.clear();
    ctx.activePhase.clear();
}

void SampleScene::reset() {
    phaseRunner_.clear();
}

}  // namespace kait
