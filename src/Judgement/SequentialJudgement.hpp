#pragma once
#include "IJudgement.hpp"
#include <memory>

namespace kait {

// 2つの判定を順番に待つ判定クラス。
// まず1つ目が成立するまで待ち、成立したら2つ目に切り替えて、
// 2つ目が成立したら全体の成立とする。
//
// 「Aを見てからBを見るまで」を表すのに使う。たとえば「青マーカーを
// 検知してから、黒に戻るまで」のように、通過をゆるく検知して
// （1回でも見えれば十分）、その後の状態変化を確実な終了条件にしたいときに使う。
// センサが揺れながら通過しないと連続検知の条件を満たせない場合、
// 1つ目の判定の連続回数を緩めておけば、多少の取りこぼしにも頑健になる。
class SequentialJudgement : public IJudgement {
public:
    SequentialJudgement(std::unique_ptr<IJudgement> first,
                        std::unique_ptr<IJudgement> second);

    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 1つ目の判定が成立して2つ目に切り替わったか
    bool firstDone() const { return firstDone_; }

private:
    std::unique_ptr<IJudgement> first_;
    std::unique_ptr<IJudgement> second_;
    bool firstDone_;
};

}  // namespace kait
