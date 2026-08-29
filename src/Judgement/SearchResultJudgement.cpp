#include "SearchResultJudgement.hpp"

namespace kait {

SearchResultJudgement::SearchResultJudgement(const BottleSampler& sampler, int requiredHits)
    : sampler_(sampler), requiredHits_(requiredHits) {}

bool SearchResultJudgement::judge(RobotContext&) {
    return sampler_.hitCount() >= requiredHits_;
}

}  // namespace kait
