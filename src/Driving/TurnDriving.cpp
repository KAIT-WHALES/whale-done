#include "TurnDriving.hpp"
#include "../Calculation/MotionLimits.hpp"

namespace kait {

TurnDriving::TurnDriving(int turnPower) : turnPower_(turnPower) {}

void TurnDriving::inspection(RobotContext& ctx) {
    // その場旋回に事前準備は不要
}

void TurnDriving::run(RobotContext& ctx) {
    // 左右逆方向のパワーを与えてその場旋回する。
    // 設定が低すぎると摩擦に負けて動かないので下限まで底上げする
    const int power = applyMinPower(turnPower_, kMinTurnPower);
    ctx.device.motor.setPower(power, -power);
}

}  // namespace kait
