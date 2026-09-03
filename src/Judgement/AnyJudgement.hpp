#pragma once
#include "IJudgement.hpp"
#include <memory>

namespace kait {

// 2つの判定のどちらかが成立したら成立とみなす判定クラス。
//
// 「線が見つかるまで直進する」のように、本来の終了条件が
// 環境しだいで永久に成立しない可能性があるとき、
// 距離の上限と組み合わせて暴走を防ぐために使う。
class AnyJudgement : public IJudgement {
public:
    AnyJudgement(std::unique_ptr<IJudgement> first,
                 std::unique_ptr<IJudgement> second);

    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 直前の judge() でどちらが成立したか（ログ用）。
    // 0 = まだ成立していない、1 = first、2 = second
    int firedBy() const { return firedBy_; }

private:
    std::unique_ptr<IJudgement> first_;
    std::unique_ptr<IJudgement> second_;
    int firedBy_ {0};
};

}  // namespace kait
