#include "BottleApproachScene.hpp"

namespace kait {

BottleApproachScene::BottleApproachScene(BottleSampler& sampler, const Config& config,
                                         const char* label)
    : StepScene(label),
      sampler_(sampler),
      config_(config),
      driving_(config_.power),
      stopGuard_(sampler_, config_.approachStopDistanceMm),
      maxDistanceGuard_(maxDistanceTarget_),
      step_(driving_) {
    step_.addObserver(sampler_);
    // 優先度は追加順。ボトル到達（本来の終了条件）を保険より先に評価する。
    step_.addGuard(stopGuard_, kBottleReached);
    step_.addGuard(maxDistanceGuard_, kMaxDistanceReached);
    addStep(step_);
}

void BottleApproachScene::onSetup(RobotContext& ctx) {
    (void)ctx;
    maxDistanceTarget_.set(config_.approachMaxDistanceMm);
}

void BottleApproachScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    (void)ctx;
    switch (outcome) {
        case kBottleReached:
        case kMaxDistanceReached:
            finish(SceneStatus::Done);
            return;
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
