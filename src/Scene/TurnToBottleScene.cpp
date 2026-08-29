#include "TurnToBottleScene.hpp"

namespace kait {

TurnToBottleScene::TurnToBottleScene(const BottleSampler& sampler, const Config& config,
                                     const char* label)
    : StepScene(label),
      sampler_(sampler),
      config_(config),
      driving_(target_, config_.turnPower),
      guard_(target_),
      step_(driving_) {
    target_.toleranceRad = config_.toleranceRad;
    step_.addGuard(guard_, kHeadingReached);
    addStep(step_);
}

void TurnToBottleScene::onSetup(RobotContext& ctx) {
    (void)ctx;
    target_.set(sampler_.detectedHeadingRad());
}

void TurnToBottleScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    (void)ctx;
    switch (outcome) {
        case kHeadingReached:
            finish(SceneStatus::Done);
            return;
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
