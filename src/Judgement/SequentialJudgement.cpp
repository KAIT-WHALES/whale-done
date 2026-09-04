#include "SequentialJudgement.hpp"

namespace kait {

SequentialJudgement::SequentialJudgement(std::unique_ptr<IJudgement> first,
                                         std::unique_ptr<IJudgement> second)
    : first_(std::move(first)), second_(std::move(second)), firstDone_(false) {}

bool SequentialJudgement::judge(RobotContext& ctx) {
    if (!firstDone_) {
        if (first_ != nullptr && first_->judge(ctx)) {
            firstDone_ = true;
        }
        return false;
    }
    return (second_ != nullptr) && second_->judge(ctx);
}

void SequentialJudgement::reset() {
    firstDone_ = false;
    if (first_ != nullptr)  first_->reset();
    if (second_ != nullptr) second_->reset();
}

}  // namespace kait
