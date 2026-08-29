#include "TurnDriving.hpp"

namespace kait {

TurnDriving::TurnDriving(int turnPower) : turnPower_(turnPower) {}

void TurnDriving::inspection(RobotContext& ctx) {
    // その場旋回に事前準備は不要
}

void TurnDriving::run(RobotContext& ctx) {
    // 左右逆方向のパワーを与えてその場旋回する
    ctx.device.motor.setPower(turnPower_, -turnPower_);
}

}  // namespace kait
