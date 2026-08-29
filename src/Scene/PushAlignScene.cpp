#include "PushAlignScene.hpp"
#include "../Calculation/utility.hpp"

namespace kait {

PushAlignScene::PushAlignScene(const Config& config, const char* label)
    : StepScene(label),
      config_(config),
      driving_(target_, config_.turnPower),
      guard_(target_),
      step_(driving_) {
    target_.toleranceRad = config_.toleranceRad;
    step_.addGuard(guard_, kHeadingReached);
    addStep(step_);
}

void PushAlignScene::onSetup(RobotContext& ctx) {
    (void)ctx;
    target_.set(config_.courseSign * (utility::kPi / 2.0));
}

void PushAlignScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    (void)ctx;
    switch (outcome) {
        case kHeadingReached:
            finish(SceneStatus::Done);
            return;
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
