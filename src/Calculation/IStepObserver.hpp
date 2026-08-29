#pragma once
#include "../Context.hpp"

namespace kait {

// 毎周期の観測（センサを読んで蓄積する）を表すインターフェース。
// 「読む」責務をここに切り出すことで、IJudgement は「読んだ結果を問い合わせるだけ」
// （副作用を持たない）に保てる。
class IStepObserver {
public:
    virtual ~IStepObserver() = default;

    // 1周期ぶんの観測を行う。Step::tick() が Guard の評価より必ず先に呼ぶ。
    virtual void observe(RobotContext& ctx) = 0;

    // Step::begin() から呼ばれる。今回のStepで溜めた観測（サンプル窓など）だけを
    // クリアする。探索全体で確定した結果（発見したボトルの座標など）まで消したい
    // 場合は、Observer実装が別途 reset() を用意し、Scenario/Sceneから明示的に呼ぶこと。
    virtual void resetObservation() {}
};

}  // namespace kait
