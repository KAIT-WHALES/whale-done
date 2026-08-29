#include "Step.hpp"

namespace kait {

Step::Step(IDriving& driving)
    : driving_(driving), guardCount_(0), observerCount_(0) {}

void Step::addGuard(IJudgement& judgement, StepOutcome outcome) {
    if (outcome == kStepRunning) {
        // kStepRunningは「未終了」の予約値なので、終了理由には使えない。
        return;
    }
    if (guardCount_ >= kMaxGuards) {
        return;
    }
    guardJudgements_[guardCount_] = &judgement;
    guardOutcomes_[guardCount_] = outcome;
    ++guardCount_;
}

void Step::addObserver(IStepObserver& observer) {
    if (observerCount_ >= kMaxObservers) {
        return;
    }
    observers_[observerCount_] = &observer;
    ++observerCount_;
}

void Step::begin(RobotContext& ctx) {
    driving_.reset(ctx);
    for (int i = 0; i < guardCount_; ++i) {
        guardJudgements_[i]->reset();
    }
    for (int i = 0; i < observerCount_; ++i) {
        observers_[i]->resetObservation();
    }
}

StepOutcome Step::tick(RobotContext& ctx) {
    // 1. 観測は終了判定より必ず先に行う（判定が最新の観測を見られるようにする）
    for (int i = 0; i < observerCount_; ++i) {
        observers_[i]->observe(ctx);
    }

    // 2. Guardを追加順に評価する。最初に成立したものを終了理由として採用する。
    for (int i = 0; i < guardCount_; ++i) {
        if (guardJudgements_[i]->judge(ctx)) {
            driving_.stop(ctx);
            return guardOutcomes_[i];
        }
    }

    // 3. どれも成立しなければ走行を続ける。
    driving_.run(ctx);
    return kStepRunning;
}

}  // namespace kait
