#include "PivotTurnDriving.hpp"

namespace kait {

PivotTurnDriving::PivotTurnDriving(int turnPower) : turnPower_(turnPower) {}

void PivotTurnDriving::inspection(RobotContext& ctx) {
    // 軸足旋回に事前準備は不要
}

void PivotTurnDriving::run(RobotContext& ctx) {
    // setPower(右, 左)。片側を0にして、もう片側だけ回す。
    if (turnPower_ >= 0) {
        ctx.device.motor.setPower(turnPower_, 0);   // 左車輪が軸
    } else {
        ctx.device.motor.setPower(0, -turnPower_);  // 右車輪が軸
    }
}

void PivotTurnDriving::setTurnPower(int turnPower) {
    turnPower_ = turnPower;
}

}  // namespace kait
