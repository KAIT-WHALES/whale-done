#include "PushScene.hpp"

namespace kait {

PushScene::PushScene(const Config& config, const char* label)
    : StepScene(label), config_(config), driving_(config_.power), step_(driving_) {
    step_.addGuard(guard_, kLineDetected);
    addStep(step_);
}

void PushScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    (void)ctx;
    switch (outcome) {
        case kLineDetected:
            finish(SceneStatus::Done);
            return;
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
