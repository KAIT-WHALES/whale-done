#pragma once
#include "../Context.hpp"

namespace kait {

class IDriving {
public:
    virtual ~IDriving() = default;

    // 走行を開始する前に呼ぶ。内部状態（PIDの積分値や旋回方向の記憶など）を
    // リセットする。事前準備が不要なら空実装でよい。
    virtual void reset(RobotContext& ctx) = 0;

    // 1周期ぶんの操作量をモータへ出力する。
    virtual void run(RobotContext& ctx) = 0;

    // 走行を止める。既定はモータ停止のみ。
    // 「いつ止めるか」を判定するのは呼び出し側（Step）の責務であり、
    // このメソッドは「止め方」だけを持つ。
    virtual void stop(RobotContext& ctx) { ctx.device.motor.setPower(0, 0); }
};


} // namespace kait
