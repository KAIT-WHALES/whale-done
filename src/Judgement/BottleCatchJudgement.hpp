#pragma once
#include "IJudgement.hpp"

namespace kait {

// 超音波センサの実測値でボトルへの接近完了（キャッチ）を判定するクラス。
// 最初のjudge()でDISTL（SPIKE APIの距離値）が有効かどうかを確認し、
// 有効ならこの先ずっとDISTLに、無効（弱いエコーで-1）ならTRAW（pbioの生の
// 往復エコー時間から求めた距離）にモードを固定する。
// モードを毎tick切り替えると1回ごとに50ms掛かるため（UltrasonicSensorの
// クラスコメント参照）、一度決めたモードだけを使い続ける。
class BottleCatchJudgement : public IJudgement {
public:
    explicit BottleCatchJudgement(double catchDistanceMm);
    bool judge(RobotContext& ctx) override;
    void reset() override;

    // キャッチとみなす距離を動的に変更する
    void setCatchDistance(double catchDistanceMm);

private:
    enum class Mode { Undecided, Distl, Traw };

    double catchDistanceMm_;
    Mode mode_;
};

}  // namespace kait
