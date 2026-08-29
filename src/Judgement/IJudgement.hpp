#pragma once
#include "../Context.hpp"

namespace kait {

// 契約：judge() は「ここまでの観測から見て終了条件を満たしたか」を返す問い合わせであり、
// 1周期(tick)あたり高々1回呼ばれることを前提にする。内部で基準点（開始時のエンコーダ値など）
// を必要とする実装は、reset() で「未初期化」に戻し、reset() 後の最初の judge(ctx) 呼び出しで
// ctx から基準点を遅延取得すること（reset() 自体に RobotContext は渡らない）。
class IJudgement {
public:
    virtual ~IJudgement() = default;
    virtual bool judge(RobotContext& ctx) = 0;

    // 判定状態をリセットする（距離判定の開始地点記録などで使用）
    virtual void reset() {}
};

}
