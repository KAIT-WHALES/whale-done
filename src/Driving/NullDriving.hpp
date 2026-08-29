#pragma once
#include "IDriving.hpp"

namespace kait {

// 何もしない走行クラス。停止して観測だけ行う区間（Step）で使う。
// run() も明示的にモータを0で止め続ける（前段の状態に依存しない）。
class NullDriving : public IDriving {
public:
    void reset(RobotContext& ctx) override { (void)ctx; }
    void run(RobotContext& ctx) override { ctx.device.motor.setPower(0, 0); }
};

}  // namespace kait
