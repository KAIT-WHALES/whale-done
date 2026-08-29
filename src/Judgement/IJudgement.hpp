#pragma once
#include "../Context.hpp"

namespace kait {

class IJudgement {
public:
    virtual ~IJudgement() = default;
    virtual bool judge(RobotContext& ctx) = 0;

    // 判定状態をリセットする（距離判定の開始地点記録などで使用）
    virtual void reset() {}
};

}
