#include "AnyJudgement.hpp"

namespace kait {

AnyJudgement::AnyJudgement(std::unique_ptr<IJudgement> first,
                           std::unique_ptr<IJudgement> second)
    : first_(std::move(first)), second_(std::move(second)) {}

bool AnyJudgement::judge(RobotContext& ctx) {
    // どちらも毎tick評価する。距離判定のように
    // 呼ばれ続けることが前提のものがあるため、短絡させない。
    const bool a = (first_ != nullptr) && first_->judge(ctx);
    const bool b = (second_ != nullptr) && second_->judge(ctx);

    if (a) {
        firedBy_ = 1;
    } else if (b) {
        firedBy_ = 2;
    }
    return a || b;
}

void AnyJudgement::reset() {
    if (first_ != nullptr)  first_->reset();
    if (second_ != nullptr) second_->reset();
    firedBy_ = 0;
}

}  // namespace kait
