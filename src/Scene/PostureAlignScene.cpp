#include "PostureAlignScene.hpp"

namespace kait {

PostureAlignScene::PostureAlignScene(const Config& config, const char* label)
    : StepScene(label),
      config_(config),
      driving_(target_, config_.turnPower),
      guard_(target_),
      step_(driving_) {
    target_.toleranceRad = config_.toleranceRad;
    step_.addGuard(guard_, kHeadingReached);
    addStep(step_);
}

void PostureAlignScene::onSetup(RobotContext& ctx) {
    (void)ctx;
    target_.set(0.0);
}

void PostureAlignScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    (void)ctx;
    switch (outcome) {
        case kHeadingReached:
            finish(SceneStatus::Done);
            return;
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
