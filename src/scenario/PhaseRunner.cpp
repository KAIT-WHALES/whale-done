#include "scenario/PhaseRunner.hpp"
#include "Context.hpp"

namespace kait {

void PhaseRunner::addPhase(std::unique_ptr<IPhase> phase) {
    phases_.push_back(std::move(phase));
}

void PhaseRunner::start(RobotContext& ctx) {
    currentIndex_ = phases_.empty() ? -1 : 0;
    entered_ = false;
    if (currentIndex_ >= 0) {
        ctx.activePhase = "Phase[0]";
    } else {
        ctx.activePhase.clear();
    }
}

void PhaseRunner::tick(RobotContext& ctx) {
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(phases_.size())) {
        return;
    }

    auto& phase = phases_[currentIndex_];

    if (!entered_) {
        phase->onEnter(ctx);
        entered_ = true;
    }

    const auto status = phase->tick(ctx);
    if (status == PhaseStatus::Running) {
        return;
    }

    phase->onExit(ctx);

    if (status == PhaseStatus::Failed) {
        // フェーズが失敗した場合は全体を終了状態にする
        currentIndex_ = static_cast<int>(phases_.size());
        entered_ = false;
        return;
    }

    // PhaseStatus::Done → 次のフェーズへ
    ++currentIndex_;
    entered_ = false;

    if (currentIndex_ >= 0 && currentIndex_ < static_cast<int>(phases_.size())) {
        ctx.activePhase = "Phase[" + std::to_string(currentIndex_) + "]";
    } else {
        ctx.activePhase.clear();
    }
}

bool PhaseRunner::finished() const {
    return currentIndex_ >= static_cast<int>(phases_.size());
}

void PhaseRunner::jumpTo(int index) {
    if (index < 0 || index >= static_cast<int>(phases_.size())) {
        return;
    }
    currentIndex_ = index;
    entered_ = false;
}

void PhaseRunner::goBack() {
    if (currentIndex_ > 0) {
        --currentIndex_;
        entered_ = false;
    }
}

int PhaseRunner::currentIndex() const {
    return currentIndex_;
}

void PhaseRunner::clear() {
    phases_.clear();
    currentIndex_ = -1;
    entered_ = false;
}

void PhaseRunner::reset(RobotContext& ctx) {
    clear();
    ctx.activePhase.clear();
}

}  // namespace kait
